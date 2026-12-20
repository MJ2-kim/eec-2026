#include <vector>
#include <string>
#include <utility>
#include "Arduino.h"
#include <math.h>
#include <vector>
#include <string.h>
#define delayMicroseconds(x) (simUs+=(x))
SerialT Serial; unsigned long simUs=0; int pwmv[20]; int dirv[20];
struct P{double x,y;}; std::vector<P> path; std::vector<std::pair<P,P>> segs; // all black segments (line + marks)
double LW=18, SPITCH=SP_, SFWD=55, VMAX=450, WB=80, TAU=0.03;
double rx,ry,rth, vl=0,vr=0; int deadMask=0; unsigned noiseSeed=1;
double distSeg(P p,P a,P b){double dx=b.x-a.x,dy=b.y-a.y,L=dx*dx+dy*dy; double t=L>0?((p.x-a.x)*dx+(p.y-a.y)*dy)/L:0; t=t<0?0:t>1?1:t; double qx=a.x+t*dx-p.x,qy=a.y+t*dy-p.y; return sqrt(qx*qx+qy*qy);}
int simRead(int pin){ simUs+=112; int i=pin-A0; if(i<0||i>6) return 0; if(deadMask&(1<<i)) return 1020+rand()%3;
 double lat=(3-i)*SPITCH; // + = right
 double sx=rx+SFWD*cos(rth)+lat*cos(rth-M_PI/2), sy=ry+SFWD*sin(rth)+lat*sin(rth-M_PI/2);
 double d=1e9; for(auto&s:segs){double q=distSeg({sx,sy},s.first,s.second); if(q<d)d=q;}
 double r=5, b=(LW/2+r-d)/(2*r); b=b<0?0:b>1?1:b;
 return (int)(980-(980-150)*b)+rand()%7-3; }
#include "sk.inc"
void addSeg(P a,P b){segs.push_back({a,b});}
// build path
double hx,hy,hh; void go(double L){P a={hx,hy}; hx+=L*cos(hh); hy+=L*sin(hh); path.push_back({hx,hy}); addSeg(a,{hx,hy});}
void arc(double R,double ang){int n=ceil(fabs(ang)/0.08); double st=ang/n; for(int k=0;k<n;k++){hh+=st/2; go(R*fabs(st)); hh+=st/2;}}
void turn(double ang){hh+=ang;}
void tick(int side,double len=35){ // side +1 right,-1 left, at current point
 double a=hh+(side>0?-M_PI/2:M_PI/2); addSeg({hx,hy},{hx+len*cos(a),hy+len*sin(a)});}
void cross(double len=60){ double a=hh+M_PI/2; addSeg({hx-len*cos(a),hy-len*sin(a)},{hx+len*cos(a),hy+len*sin(a)});}
double DEG=M_PI/180;
void buildTrack(){ hx=0;hy=0;hh=0; path.push_back({0,0});
 go(150); tick(-1); go(150); tick(+1); go(100);
 arc(90,180*DEG);            // hairpin left
 go(120); cross(); go(180); tick(-1); go(100);
 // sawtooth: sharp corners
 for(int k=0;k<3;k++){ turn(-115*DEG); go(110); tick(+1); turn(115*DEG); go(110); tick(-1);} 
 go(80); arc(70,-100*DEG); go(200); tick(+1); go(100); arc(60,-90*DEG); go(250);
}
double progress(double &dev){ // arc length of nearest path point
 double best=1e9,acc=0,bestS=0; for(size_t k=1;k<path.size();k++){P a=path[k-1],b=path[k]; double L=hypot(b.x-a.x,b.y-a.y); double dx=b.x-a.x,dy=b.y-a.y; double t=((rx+SFWD*0-a.x)*dx+(ry-a.y)*dy)/(L*L); t=t<0?0:t>1?1:t; double d=hypot(a.x+t*dx-rx,a.y+t*dy-ry); if(d<best){best=d;bestS=acc+t*L;} acc+=L;} dev=best; return bestS;}
double totalLen(){double a=0; for(size_t k=1;k<path.size();k++) a+=hypot(path[k].x-path[k-1].x,path[k].y-path[k-1].y); return a;}
int main(int argc,char**argv){
 deadMask = argc>1? atoi(argv[1]):0; const char* cmds = argc>2? argv[2]:"";
 buildTrack(); double TL=totalLen(); {FILE*g=fopen("segs.txt","w"); for(auto&q:segs) fprintf(g,"%f %f %f %f\n",q.first.x,q.first.y,q.second.x,q.second.y); fclose(g);}
 rx=0;ry=0;rth=0; setup();
 // calibrate: white with robot off line, then sweep: fake by setting whiteV/blackV directly through commands
 double sx=rx,sy=ry; rx=0; ry=-300; Serial.in="w\n"; for(int k=0;k<5;k++) loop();
 // sweep: move sideways across line over 4 s inside calSweep: emulate by moving robot during reads -> simpler: set blackV via second pose
 rx=-SFWD; ry=0; // sensor bar centered at line start
 { for(int i=0;i<7;i++){ if(deadMask&(1<<i)) {C.blackV[i]=1021;} else { double save=ry; double best=1023; for(double off=-60;off<=60;off+=2){ ry=off; int v=simRead(A0+i); if(v<best)best=v;} ry=save; C.blackV[i]=(int)best;} bool ok=abs(C.blackV[i]-C.whiteV[i])>=80; if(ok) C.useMask|=1<<i; else C.useMask&=~(1<<i);} C.calibrated=1; }
 rx=sx-SFWD+10; ry=sy; rth=0;
 {std::string c(cmds); for(auto&ch:c) if(ch==';') ch='\n'; Serial.in=c+"\ng\n";} 
 double t=0, maxDev=0, lastProg=0; int searches=0; bool inSearch=false; int crosses=0; bool inCross=false;
 FILE*f=fopen("traj.txt","w");
 while(t<40){ unsigned long t0=simUs; loop(); if(simUs-t0<500) simUs=t0+500; double dt=(simUs-t0)/1e6; t+=dt;
   int L= (dirv[8]==LOW)? pwmv[5]:-pwmv[5]; int R=(dirv[9]==HIGH)? pwmv[6]:-pwmv[6];
   double tl=VMAX*L/255.0, tr=VMAX*R/255.0; vl+= (tl-vl)*dt/TAU; vr+=(tr-vr)*dt/TAU;
   double v=(vl+vr)/2, w=(vr-vl)/WB; rx+=v*cos(rth)*dt; ry+=v*sin(rth)*dt; rth+=w*dt;
   double dev; double s=progress(dev); if(dev>maxDev && s>20 && s<TL-20) maxDev=dev; if(s>lastProg) lastProg=s;
   bool se=!strcmp(mode,"search"); if(se&&!inSearch){ searches++; if(getenv("DBG")) printf("search start t=%.2f s=%.0f e=%.2f side=%d hold=%d x:",t,s,e,turnSide,(int)(millis()<turnSideUntil)); if(getenv("DBG")){for(int i=6;i>=0;i--) printf(" %.1f",x[i]); printf("\n");} } if(!se&&inSearch&&getenv("DBG")) printf("  found t=%.2f s=%.0f e=%.2f th=%.0f\n",t,s,e,rth*57.3); inSearch=se;
   bool cr=!strcmp(mode,"cross"); if(cr&&!inCross) crosses++; inCross=cr;
   if(getenv("DBG2") && t>7.0 && t<8.0){ static int kk=0; if(++kk%10==0){ printf("t=%.3f s=%.0f dev=%.0f th=%.0f %s e=%.2f L=%d R=%d x:",t,s,dev,rth*57.3,mode,e,outL,outR); for(int i=6;i>=0;i--) printf(" %.1f",x[i]); printf("\n");} }
   static int k=0; if(++k%20==0) fprintf(f,"%f %f %s\n",rx,ry,mode);
   if(!running) break; if(s>TL-60 && dev<40) break; if(dev>150){ printf("DERAILED at s=%.0f t=%.2f\n",s,t); break;}
 }
 fclose(f);
 double dev; double s=progress(dev);
 printf("dead=%d cmds=[%s] time=%.2fs progress=%.0f/%.0f mm maxDev=%.0fmm searches=%d crossEvents=%d running=%d\n",deadMask,cmds,t,s,TL,maxDev,searches,crosses,running);
}
