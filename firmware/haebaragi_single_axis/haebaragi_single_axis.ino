/* Haebaragi single-axis experiment | ESP32 Arduino core 3.x/4.x
 * GPIO19 is never driven. A failed servo may still receive POWER.
 * Keep PV covered / power off during upload and monitor-only operation.
 * Enable each actuator only after the real hardware safety checks.
 * X stops software, not electrical power. Disconnect power on faults.
 */
#include <Arduino.h>
#include <Wire.h>
#include <math.h>
#include <ctype.h>

// ===== Operator configuration: no unverified duty is assumed safe =====
constexpr bool MPPT_VERIFIED = false;
constexpr float DUTY_MIN = -1.0f;   // measured safe lower duty (0..1)
constexpr float DUTY_MAX = -1.0f;   // measured safe upper duty (0..1)
constexpr float DUTY_START = -1.0f; // measured safe initial duty
constexpr float DUTY_STOP = -1.0f;  // measured safe low-output duty
constexpr bool AZ_POWER_VERIFIED = false; // only after failed EL motor power safety established
constexpr int AZ_DIR = +1; // verify physical direction
constexpr int AZ_MIN = 1475, AZ_MAX = 1525, AZ_CENTER = 1500;
constexpr int AZ_STEP = 5, DB_START = 70, DB_STOP = 35;
constexpr int AZ_PIN = 18, EL_PIN = 19, FB_PIN = 25;
constexpr int PV_SDA=21, PV_SCL=22, OUT_SDA=16, OUT_SCL=17, SV_SDA=26, SV_SCL=27;
constexpr int LDR_PINS[4]={32,34,35,33};
constexpr float OUT_V_MAX=8.0f, OUT_I_MAX=0.805f, PV_V_MIN=8.0f;
constexpr uint32_t SAMPLE_MS=20, LOG_MS=100, SETTLE_MS=300, AVG_MS=120;
constexpr uint32_t TRACK_MS=350, MOVE_GUARD_MS=500;
constexpr int N=5, ROUNDS=8, SWEEP_POINTS=41;
constexpr float PO_STEP=.02f, FINE_STEP=.01f, W=.40f, C1=1.20f, C2=1.60f;
constexpr float DROP_RATIO=.20f, DROP_MIN=.30f;
constexpr uint32_t RESEARCH_MS=8000;

struct Reading { float v=NAN,i=NAN,p=NAN; bool ok=false,clip=false; };
Reading pv,out,sv;
bool pvInit=false,outInit=false,svInit=false;
int secondary=-1;
int rawLdr[4]={0}; float ldr[4]={NAN,NAN,NAN,NAN};
int az=0, azMotion=0; float azOffset=0;
bool azAttached=false, fbAttached=false, moving=false, turn=false;
uint32_t movedAt=0, trackAt=0, sampleAt=0, logAt=0, ldrAt=0, svAt=0, seq=0;
char mode='M';
const char *state="MONITOR";
float duty=NAN, candidate=NAN, prevP=NAN, prevD=NAN, refP=NAN;
int direction=-1, drops=0; uint32_t lockAt=0;
enum Phase { IDLE, PO_BASE, PO_STEP_PHASE, PSO, BEST, SCAN, SCAN_BEST, DONE, FAULT };
Phase phase=IDLE;
struct Particle {float x,v,best,p; bool valid;};
Particle swarm[N]; int particle=0, roundNo=0, scanIndex=0;
float globalD=NAN,globalP=NAN,scanD=NAN,scanP=NAN;
bool evaluating=false; uint32_t appliedAt=0,lastEvalSample=0; int count=0;
float sumV=0,sumI=0,sumP=0; bool windowOK=true, boundary=false;

bool reg(TwoWire &b,uint8_t a,uint8_t r,uint16_t &x){
  b.beginTransmission(a); b.write(r);
  if(b.endTransmission(false)!=0 || b.requestFrom(a,size_t(2))!=2) return false;
  int h=b.read(),l=b.read(); if(h<0||l<0)return false;
  x=(uint16_t(h)<<8)|uint16_t(l); return true;
}
bool selectBus(int sda,int scl){
  if(secondary==sda)return true;
  if(secondary!=-1 && !Wire1.end()){secondary=-2;return false;}
  secondary=-1; if(!Wire1.begin(sda,scl,100000))return false;
  Wire1.setTimeOut(5);secondary=sda;return true;
}
Reading readIna(TwoWire &b,uint8_t a,bool ready,bool &configured){
  Reading r;
  if(!ready)return r;
  if(!configured){b.beginTransmission(a);b.write(uint8_t(0));b.write(uint8_t(0x41));b.write(uint8_t(0x27));configured=b.endTransmission()==0;return r;}
  uint16_t status,v,i;
  if(!reg(b,a,6,status)){configured=false;return r;}
  if(!(status&8))return r;
  if(!reg(b,a,2,v)||!reg(b,a,1,i)){configured=false;return r;}
  r.v=v*.00125f; r.i=(int16_t)i*.000025f;
  r.clip=(i==0x7fff || i==0x8000);r.ok=v<=28800&&!r.clip;
  if(r.ok)r.p=r.v*r.i;return r;
}
bool pvBus=false;
void samplePair(){pv=readIna(Wire,0x40,pvBus,pvInit);out=readIna(Wire1,0x40,selectBus(OUT_SDA,OUT_SCL),outInit);++seq;}
bool boundsOK(){return MPPT_VERIFIED && DUTY_MIN>0 && DUTY_MAX<1 && DUTY_MIN<DUTY_MAX && DUTY_START>=DUTY_MIN && DUTY_START<=DUTY_MAX && DUTY_STOP>=DUTY_MIN && DUTY_STOP<=DUTY_MAX;}
bool writeDuty(float d){
  if(!boundsOK()||!fbAttached||!(d>=DUTY_MIN&&d<=DUTY_MAX))return false;
  if(!ledcWrite(FB_PIN,lroundf(d*4096)))return false;duty=d;return true;
}
bool attachFB(){if(!boundsOK())return false;if(fbAttached)return writeDuty(DUTY_STOP);
  fbAttached=ledcAttachChannel(FB_PIN,10000,12,8);return fbAttached&&writeDuty(DUTY_STOP);}
bool writeAz(int us){if(!azAttached||us<AZ_MIN||us>AZ_MAX)return false;
  if(!ledcWrite(AZ_PIN,lroundf(us*65536.0/20000.0)))return false;
  az=us;moving=true;movedAt=millis();return true;}
bool attachAz(){if(!AZ_POWER_VERIFIED)return false;if(azAttached)return az>0;
  azAttached=ledcAttachChannel(AZ_PIN,50,16,0);return azAttached&&writeAz(AZ_CENTER);}
bool tracks(){return mode=='T'||mode=='B'||mode=='D';}
bool hybrid(){return mode=='C'||mode=='D';}
bool powerMode(){return mode=='A'||mode=='B'||mode=='C'||mode=='D'||mode=='S';}
void stopControl(bool fault,const char *why){
  evaluating=false;turn=false;azMotion=0;mode='M';phase=fault?FAULT:IDLE;
  state=fault?"FAULT":"MONITOR";
  if(fbAttached && !writeDuty(DUTY_STOP))Serial.println("# STOP_PWM_FAILED");
  // Keep last servo pose to avoid sudden gravity-driven motion; cut external power safely.
  Serial.printf("# %s,%s; stop is NOT power cutoff\n",fault?"FAULT":"STOP",why);
}
void sampleLdr(){for(int j=0;j<4;j++){rawLdr[j]=analogRead(LDR_PINS[j]);ldr[j]=isnan(ldr[j])?rawLdr[j]:ldr[j]+.30f*(rawLdr[j]-ldr[j]);}}
void track(uint32_t now){
  if(!tracks()||!azAttached||evaluating||moving||now-trackAt<TRACK_MS)return;
  if(mode!='T'&&!turn)return;turn=false;trackAt=now;
  if(rawLdr[2]>=4090||rawLdr[3]>=4090||rawLdr[2]<=5||rawLdr[3]<=5||!isfinite(ldr[2])||!isfinite(ldr[3])){azMotion=0;return;}
  float e=ldr[2]-ldr[3]-azOffset;int sign=e>0?1:-1;
  if(fabsf(e)<=DB_STOP||azMotion!=sign)azMotion=0;
  if(fabsf(e)>=DB_START)azMotion=sign;
  int next=constrain(az+AZ_DIR*azMotion*AZ_STEP,AZ_MIN,AZ_MAX);
  if(next==az)return;
  if(!writeAz(next)){stopControl(true,"AZ_PWM");return;}
  if(mode!='T'){candidate=duty;phase=PO_BASE;prevP=prevD=refP=NAN;drops=0;}
}
float rand01(){return random(1000000L)/1000000.0f;}
void startPSO(){randomSeed(22601);particle=0;roundNo=1;globalD=globalP=NAN;
  for(int j=0;j<N;j++){float d=DUTY_MIN+(DUTY_MAX-DUTY_MIN)*j/(N-1);swarm[j]={d,0,d,0,false};}
  phase=PSO;candidate=swarm[0].x;refP=NAN;drops=0;Serial.println("# PSO_START");}
void nextPSO(bool valid,float p){Particle &s=swarm[particle];
  if(valid){if(!s.valid||p>s.p){s.best=s.x;s.p=p;s.valid=true;}if(!isfinite(globalP)||p>globalP){globalP=p;globalD=s.x;}}
  if(++particle<N){candidate=swarm[particle].x;return;}
  float low=swarm[0].x,high=low;for(auto &a:swarm){low=fminf(low,a.x);high=fmaxf(high,a.x);}
  if(roundNo>=ROUNDS||(isfinite(globalP)&&high-low<=.03f)){
    if(!isfinite(globalD)){stopControl(true,"NO_VALID_PSO");return;}phase=BEST;candidate=globalD;return;}
  for(int j=0;j<N;j++){auto &a=swarm[j];float span=DUTY_MAX-DUTY_MIN;
    if(!isfinite(globalP)){a.x=DUTY_MIN+span*(j+rand01())/N;a.v=0;continue;}
    float v=W*a.v+(a.valid?C1*rand01()*(a.best-a.x):0)+C2*rand01()*(globalD-a.x);
    float next=constrain(a.x+constrain(v,-span,span),DUTY_MIN,DUTY_MAX);a.v=next-a.x;a.x=next;}
  ++roundNo;particle=0;candidate=swarm[0].x;
}
float perturb(float d){if(d<=DUTY_MIN)direction=1;if(d>=DUTY_MAX)direction=-1;
  return constrain(d+direction*(hybrid()?FINE_STEP:PO_STEP),DUTY_MIN,DUTY_MAX);}
void finishEval(bool valid,float v,float i,float p){
  Serial.printf("# eval,%lu,%c,%d,%.5f,%d,%.5f,%.6f,%.6f\n",(unsigned long)millis(),mode,int(phase),duty,int(valid),v,i,p);
  if(phase==PSO){nextPSO(valid,p);return;}
  if(phase==SCAN){Serial.printf("# sweep,%d,%.5f,%d,%.5f,%.6f,%.6f\n",scanIndex,duty,int(valid),v,i,p);
    if(valid&&(!isfinite(scanP)||p>scanP)){scanP=p;scanD=duty;}
    if(++scanIndex<SWEEP_POINTS)candidate=DUTY_MIN+(DUTY_MAX-DUTY_MIN)*scanIndex/(SWEEP_POINTS-1);
    else if(isfinite(scanD)){phase=SCAN_BEST;candidate=scanD;}else stopControl(true,"NO_VALID_SWEEP");return;}
  if(phase==SCAN_BEST){if(!valid){stopControl(true,"INVALID_SCAN_BEST");return;}phase=DONE;state="SWEEP_DONE";Serial.printf("# SWEEP_BEST,%.5f,%.6f,%.6f\n",duty,scanP,p);return;}
  if(!valid){stopControl(true,"INVALID_EVALUATION");return;}
  if(phase==BEST){lockAt=millis();refP=p;drops=0;}
  bool compared=phase==PO_STEP_PHASE&&isfinite(prevP);
  if(compared&&p<prevP)direction=-direction;
  if(hybrid()&&phase!=BEST){if(!isfinite(refP))refP=p;
    if(millis()-lockAt>=RESEARCH_MS&&refP>=DROP_MIN&&p<=refP*(1-DROP_RATIO))++drops;else drops=0;
    refP=fmaxf(p,refP*.998f);if(drops>=3){startPSO();return;}}
  prevP=p;prevD=duty;candidate=perturb(duty);phase=PO_STEP_PHASE;turn=compared&&tracks();
}
void startEval(){if(!powerMode()||evaluating||moving||phase==DONE||phase==FAULT)return;
  if(!pv.ok||pv.v<PV_V_MIN||!out.ok){stopControl(true,"INPUT_OR_SENSOR_NOT_READY");return;}
  if(!writeDuty(candidate)){stopControl(true,"PWM_WRITE");return;}
  appliedAt=millis();lastEvalSample=0;sumV=sumI=sumP=0;count=0;windowOK=true;boundary=false;evaluating=true;
}
void observe(uint32_t now){if(!evaluating)return;uint32_t age=now-appliedAt;
  if(age<SETTLE_MS||age>SETTLE_MS+AVG_MS)return;
  if(!pv.ok||!out.ok||pv.i<0||fabsf(out.i)>OUT_I_MAX){windowOK=false;return;}
  if(!boundary){boundary=true;lastEvalSample=age;return;}
  if(age-lastEvalSample>45)windowOK=false;lastEvalSample=age;
  sumV+=pv.v;sumI+=pv.i;sumP+=pv.p;++count;
}
void evalTick(uint32_t now){if(!evaluating||now-appliedAt<SETTLE_MS+AVG_MS)return;
  evaluating=false;bool ok=windowOK&&count>=3&&lastEvalSample>=SETTLE_MS+AVG_MS-45;
  finishEval(ok,ok?sumV/count:NAN,ok?sumI/count:NAN,ok?sumP/count:NAN);
}
void header(){Serial.println("t_ms,sample_seq,mode,state,pwm_cmd,pv_v_V,pv_i_A,pv_p_W,out_v_V,out_i_A,out_p_W,servo_v_V,servo_i_A,servo_p_W,servo_clip,az_us,el_us,tracking,motor_moving,ldr_top,ldr_bottom,ldr_motor,ldr_opposite,pso_iter,pso_particle,data_valid");}
void logRow(uint32_t now){const char *s=state;
  if(powerMode()&&phase!=DONE)s=phase==PSO?"PSO":phase==BEST?"GBEST":phase==SCAN?"SWEEP":phase==SCAN_BEST?"SWEEP_BEST":"PO";
  Serial.printf("%lu,%lu,%c,%s,%.5f,%.5f,%.6f,%.6f,%.5f,%.6f,%.6f,%.5f,%.6f,%.6f,%d,%d,0,%d,%d,%d,%d,%d,%d,%d,%d,%d\n",(unsigned long)now,(unsigned long)seq,mode,s,duty,pv.v,pv.ok?pv.i:NAN,pv.p,out.v,out.ok?out.i:NAN,out.p,sv.v,sv.ok?sv.i:NAN,sv.p,int(sv.clip),az,int(tracks()),int(moving),rawLdr[0],rawLdr[1],rawLdr[2],rawLdr[3],phase==PSO?roundNo:0,phase==PSO?particle+1:0,int(pv.ok&&out.ok));}
void help(){Serial.println("# M monitor; F arm verified FB idle; T AZ-only; A fixed PO; B AZ PO; C fixed hybrid; D AZ hybrid; S sweep; X stop; K calibrate AZ; L LDR; ? help");Serial.println("# GPIO19 disabled; failed servo may still be powered. X is not power isolation.");}
void choose(char c){
  if(c=='M'||c=='X'){stopControl(false,"operator");return;}
  if((c=='T'||c=='B'||c=='D')&&!AZ_POWER_VERIFIED){Serial.println("# BLOCKED: AZ_POWER_VERIFIED=false");return;}
  if(c!='T'&&!boundsOK()){Serial.println("# BLOCKED: verified MPPT duty bounds required");return;}
  if(c!='T'&&(!pv.ok||pv.v<PV_V_MIN||!out.ok)){Serial.println("# BLOCKED: PV >=8V and valid sensors required");return;}
  stopControl(false,"mode change");
  if((c=='T'||c=='B'||c=='D')&&!attachAz()){stopControl(true,"AZ_INIT");return;}
  if(c!='T'&&!attachFB()){stopControl(true,"FB_INIT");return;}
  mode=c;direction=-1;prevP=prevD=refP=NAN;drops=0;turn=false;
  if(c=='T'){phase=IDLE;state="AZ_TRACK";}
  else if(c=='S'){scanIndex=0;scanP=scanD=NAN;candidate=DUTY_MIN;phase=SCAN;}
  else if(hybrid())startPSO();else{phase=PO_BASE;candidate=DUTY_START;}
  Serial.printf("# MODE,%c,SINGLE_AXIS\n",mode);header();
}
void commands(){for(int n=0;n<32&&Serial.available();n++){
  char c=toupper(Serial.read());switch(c){case 'M':case 'T':case 'A':case 'B':case 'C':case 'D':case 'S':case 'X':choose(c);break;
  case 'F':if(mode!='M'||!boundsOK())Serial.println("# FB_ARM_BLOCKED");else if(!attachFB())stopControl(true,"FB_INIT");else Serial.println("# FB_ARMED: verified stop duty; inspect before supplying PV");break;
  case 'K':if(mode!='M'||rawLdr[2]>=4090||rawLdr[3]>=4090||rawLdr[2]<=5||rawLdr[3]<=5||!isfinite(ldr[2])||!isfinite(ldr[3]))Serial.println("# CALIBRATION_BLOCKED");else{azOffset=ldr[2]-ldr[3];Serial.printf("# AZ_OFFSET,%.1f\n",azOffset);}break;
  case 'L':Serial.printf("# LDR,%d,%d,%d,%d,AZ_ERROR=%.1f\n",rawLdr[0],rawLdr[1],rawLdr[2],rawLdr[3],ldr[2]-ldr[3]-azOffset);break;case '?':help();break;}}}
void setup(){Serial.begin(115200);pinMode(EL_PIN,INPUT);pinMode(AZ_PIN,INPUT);pinMode(FB_PIN,INPUT);analogReadResolution(12);pvBus=Wire.begin(PV_SDA,PV_SCL,100000);Wire.setTimeOut(5);help();header();}
void loop(){commands();uint32_t now=millis();if(moving&&now-movedAt>=MOVE_GUARD_MS)moving=false;
  if(now-sampleAt>=SAMPLE_MS){sampleAt=now;samplePair();now=millis();
    if(fbAttached&&phase!=FAULT&&((isfinite(out.v)&&out.v>=OUT_V_MAX)||out.clip||(out.ok&&fabsf(out.i)>=OUT_I_MAX)||(powerMode()&&pv.ok&&pv.v<PV_V_MIN)))stopControl(true,"POWER_LIMIT");
    observe(now);}
  if(now-svAt>=100){svAt=now;sv=readIna(Wire1,0x44,selectBus(SV_SDA,SV_SCL),svInit);
    if(tracks()&&(sv.clip||!sv.ok||sv.v<4.8f)){stopControl(true,"SERVO_POWER_INVALID_OR_CLIPPED");}}
  if(now-ldrAt>=50){ldrAt=now;sampleLdr();}
  evalTick(millis());track(millis());startEval();now=millis();if(now-logAt>=LOG_MS){logAt=now;logRow(now);}}
