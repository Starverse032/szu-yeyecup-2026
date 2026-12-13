#include "v310_vision.h"

#ifdef V250_FREESTANDING
#include <stddef.h>
#ifdef _WIN32
int _fltused=0;
#endif
/* Compiler-lowered memory operations, with no operating-system dependency. */
void *memset(void *p,int v,size_t n){
    volatile unsigned char *d=p;
    while(n--)*d++=(unsigned char)v;
    return p;
}
void *memcpy(void *p,const void *q,size_t n){
    volatile unsigned char *d=p;
    const unsigned char *s=q;
    while(n--)*d++=*s++;
    return p;
}
#endif
static double ab(double x){return x<0?-x:x;}
static double atan_series(double x){
    double a=x*x, t=x, s=x;
    for(int j=3;j<=25;j+=2){t*= -a;s+=t/j;}
    return s;
}
static double angle(double x){
    double a=ab(x), y;
    const double q=.78539816339744830962, h=1.57079632679489661923;
    if(a>2.414213562373095)y=h-atan_series(1/a);
    else if(a>.414213562373095)y=q+atan_series((a-1)/(a+1));
    else y=atan_series(a);
    return x<0?-y:y;
}
/* The hardware has IEEE binary64 sqrt (including the board's RV64 D). */
static double root(double x){return __builtin_sqrt(x);}

enum { W=101, H=48, N=W*H, HF=78, CW=33, C0=34, LOOK=40 };
typedef struct { uint32_t lum; uint16_t bg,uv; uint8_t lu,lv,bu,bv,valid; } Map;
typedef struct { double h,s; int score; } Cap;
typedef struct { double e,s; int mode,confidence; } Line;
typedef struct { double x,k; int points,near; } Rail;
typedef struct {
    V310Metric metric;
    Cap observed_l, last_wall;
    uint32_t joined_ms, last_wall_ms;
    uint32_t geom_lane_ms,geom_eave_ms; Cap geom_eave; Line geom_lane;int l_valid,l_none; Cap inn,secondary,prev_inner; uint32_t prev_inner_ms,inner_ms,secondary_ms,secondary_open; int inn_n,secondary_valid; double inner_x,inner_vel,secondary_vel;
    Map map[N];
    uint8_t luma[N], blue[N], use[N], ink[N], cap[N], bg[240][80];
    Map fmap[(HF-H)*CW];
    uint8_t fluma[HF*CW], fuse[HF*CW], fcap[HF*CW];
    uint16_t capsum[HF][CW];
    uint8_t lo[H],hi[H];
    double sd,ss;
    uint32_t pivot_ms,prev_ms,eave_ms,elbow_ms,track_ms;
    Cap previous,pending,elbow,track;
    Cap wall,elbow_last,entrance_cap,proved_alias_last;
    uint32_t pending_ms,wall_ms,elbow_last_ms,entrance_ms,proved_alias_ms,proved_alias_last_ms;
    int wall_gap,entrance_valid,elbow_limited;
    double elbow_a,elbow_k,entrance_s;
    Line single;
    v250_diagnostics diag;
    const char *reason;
    double nose,pivot_at;
    uint32_t pivot_min;
    int finish,soft_enabled,soft_used; double dash_y;
    int pivot, timeout, exit_n, single_n, single_pending, eave_active;
} Vision;

static int min_i(int a,int b){return a<b?a:b;}
static int max_i(int a,int b){return a>b?a:b;}
static int clamp_i(int x,int a,int b){return min_i(max_i(x,a),b);}
static double clamp_d(double x,double a,double b){return x<a?a:x>b?b:x;}
static double spread(double s){return root(1+s*s);}
static int round_i(double f){int i=(int)f;if(f<i)--i;double d=f-i;return i+(d>.5||(d==.5&&i%2));}
static int gi(double x,double y){return clamp_i(round_i(y-28),0,H-1)*W+clamp_i(round_i(x+50),0,W-1);}
static int valid_i(const Vision *c,double x,double y){return y>=28&&y<=75&&c->map[gi(x,y)].valid;}
static int cap_i(const Vision *c,double x,double y){
    int r=round_i(y-28), i=round_i(x)+16;
    if(y<28||y>105||i<0||i>=CW)return -1;
    int valid=r<H?c->map[r*W+C0+i].valid:c->fmap[(r-H)*CW+i].valid;
    return valid?r*CW+i:-1;
}
static int cap_dark(const Vision *c,int idx){return idx>=0&&c->fcap[idx];}
static int white(const Vision *c,double x,double y){return valid_i(c,x,y)&&!c->ink[gi(x,y)];}
static int black(const Vision *c,double x,double y){return valid_i(c,x,y)&&c->ink[gi(x,y)];}

uint32_t v250_vision_abi(void){return 0x00025001;}
uint32_t v250_vision_context_bytes(void){return sizeof(Vision);}
uint32_t v250_vision_observation_bytes(void){return sizeof(v250_observation);}
void v250_vision_reset(void *ctx){
    if(!ctx)return;
    Vision *c=ctx;
    /* Volatile avoids lowering reset to a new C runtime requirement. */
    for(uint32_t j=0;j<sizeof *c;j++)((volatile uint8_t *)c)[j]=0;
    c->nose=10.5;c->pivot_at=21.4;c->pivot_min=240;c->reason="ok";
    c->diag.bg_p80=c->diag.turn_age_ms=-1;
    /* Projection is the archived v206, 4 point 320x240 homography.
       5-bit fractional remap positions mirror the camera oracle's interpolation. */
    for(int r=0;r<HF;r++){
        if(r<H)c->lo[r]=W-1;
        for(int i=(r<H?0:C0);i<(r<H?W:C0+CW);i++){
            double x=i-50,y=r+28;
            double d=-0.4678709649390264*x+20.511369912707163*y+1.0;
            float u=(float)((6543.479198823671*x+3484.334087710082*y+2814.0767647679163)/d);
            float v=(float)((-128.08036914661932*x-1726.7713757920285*y+167850.505094306)/d);
            Map *m=r<H?c->map+r*W+i:c->fmap+(r-H)*CW+(i-C0);
            m->valid=u>=0&&u<=319&&v>=(r<H?0:2)&&v<=239;
            if(r<H&&m->valid){c->lo[r]=min_i(c->lo[r],i); c->hi[r]=i;}
            u=(float)clamp_d(u,0,319);
            v=(float)clamp_d(v,0,239);
            const int uf=round_i(32*u),vf=round_i(32*v),bf=round_i(8*(u-1));
            /* Saturate this tiny negative subpixel at the left image border. */
            const int bq=max_i(bf,0);
            m->lum=(uint32_t)((vf/32)*320+uf/32);
            m->bg=(uint16_t)((vf/32)*80+bq/32);
            m->uv=(uint16_t)(((int)v/2*160+(int)u/2)*2);
            m->lu=uf%32; m->lv=vf%32; m->bu=bq%32; m->bv=vf%32;
            if(uf/32==319)m->lu=0;
            if(bq/32==79)m->bu=0;
            if(vf/32==239)m->lv=m->bv=0;
        }
    }
}
static int interpolate(const uint8_t *p,int stride,int fx,int fy){
    int t=p[0]*(32-fx)+(fx?p[1]*fx:0);
    int b=fy?p[stride]*(32-fx)+(fx?p[stride+1]*fx:0):0;
    return (t*(32-fy)+b*fy+512)/1024;
}
static int masks(Vision *c,const uint8_t *data){
    int hist[256]={0}, n=0, bg80=0;
    int top=239,bot=0;
    for(int i=0;i<N;i++){
        const Map *m=c->map+i;
        c->luma[i]=c->blue[i]=c->use[i]=c->ink[i]=c->cap[i]=0;
        c->luma[i]=(uint8_t)interpolate(data+m->lum,320,m->lu,m->lv);
        const uint8_t *uv=data+76800+m->uv;
        int v=uv[0],u=uv[1];
        c->blue[i]=(u>=141&&u-v>=19)||(u>=133&&v<=108);
        if(!m->valid)continue;
        int row=m->lum/320;
        top=min_i(top,row);bot=max_i(bot,row+!!m->lv);
    }
    for(int r=0;r<H;r++)for(int i=0;i<W;i++){
        int k=r*W+i;
        if(!c->map[k].valid || c->blue[k] || (i&&c->blue[k-1]) ||
           (r&&(c->blue[k-W]||(i&&c->blue[k-W-1]))))continue;
        c->use[k]=1;
        if(!(r%2)&&i>=25&&i<=75&&i%2){hist[c->luma[k]]++;n++;}
    }
    for(int q=(4*n-1)/5;n&&bg80<255;bg80++){if(q<hist[bg80])break;q-=hist[bg80];}
    int dark=min_i(55,bg80*45/100), ceil=min_i(100,max_i(65,bg80*62/100));
    for(int r=top;r<=bot;r++){
        const uint8_t *row=data+320*r;
        int sum=6*row[1];
        for(int j=1;j<6;j++)sum+=row[1+j*4];
        for(int j=0;j<80;j++){
            c->bg[r][j]=(uint8_t)((sum+5)/11);
            sum+=row[1+4*min_i(79,j+6)]-row[1+4*max_i(0,j-5)];
        }
    }
    for(int r=0;r<HF;r++)for(int i=0;i<CW;i++){
        int k=r*CW+i;
        if(r<H){c->fluma[k]=c->luma[r*W+C0+i];c->fuse[k]=c->use[r*W+C0+i];}
        else{
            const Map *m=c->fmap+(r-H)*CW+i;const uint8_t *uv=data+76800+m->uv;
            int blue=(uv[1]>=141&&uv[1]-uv[0]>=19)||(uv[1]>=133&&uv[0]<=108);
            c->fluma[k]=(uint8_t)interpolate(data+m->lum,320,m->lu,m->lv);
            c->fuse[k]=(uint8_t)(m->valid&&!blue);
        }
    }
    for(int r=0;r<HF;r++){
        int sum=0;
        for(int dx=-8;dx<=8;dx++)
            sum+=c->fluma[r*CW+clamp_i(dx,0,CW-1)];
        for(int i=0;i<CW;i++){
            c->capsum[r][i]=(uint16_t)sum;
            sum+=c->fluma[r*CW+min_i(CW-1,i+9)]-c->fluma[r*CW+max_i(0,i-8)];
        }
    }
    for(int i=0;i<CW;i++){
        int sum=0;
        for(int dy=-8;dy<=8;dy++)sum+=c->capsum[clamp_i(dy,0,HF-1)][i];
        for(int r=0;r<HF;r++){
            int k=r*CW+i,z=c->fluma[k];
            c->fcap[k]=c->fuse[k]&&z<=ceil&&(z<dark||z<=((sum+144)/289)-27);
            if(r<H)c->cap[r*W+C0+i]=c->fcap[k];
            sum+=c->capsum[min_i(HF-1,r+9)][i]-c->capsum[max_i(0,r-8)][i];
        }
    }
    for(int i=0;i<N;i++)if(c->use[i]){
        const Map *m=c->map+i;
        const int z=c->luma[i];
        c->ink[i]=z<dark||interpolate(&c->bg[0][0]+m->bg,80,m->bu,m->bv)-z>13;
    }
    return bg80;
}
static void fit_xy(const double *x,const double *y,int n,double *s,double *b){
    double a=0,c=0,d=0,e=0;
    for(int i=0;i<n;i++){a+=x[i];c+=y[i];d+=x[i]*x[i];e+=x[i]*y[i];}
    double den=n*d-a*a;
    *s=den?(n*e-a*c)/den:0; *b=(c-*s*a)/n;
}
static void fit_front(const double *x,const double *y,int n,double *s,double *b){
    /* np.float64 x, np.float32 Y grid: original centered double dot, but
       mean(y) rounds to float32 before the double intercept subtraction. */
    double sx=0;
    float sy=0;
    for(int i=0;i<n;i++){sx+=x[i];sy+=(float)y[i];}
    const double xm=sx/n;
    double cov=0,var=0;
    for(int i=0;i<n;i++){
        const double xx=x[i]-xm;
        cov+=xx*y[i];var+=xx*xx;
    }
    *s=var?cov/var:0;
    *b=(double)(sy/(float)n)-*s*xm;
}
static void fit_rail(const double *x,const double *y,int n,double *s,double *b){
    /* Frozen _grid_ols (NumPy 2.x): integer/half integer sums are exact;
       the final slope, intercept and residual operations are float32. */
    double a=0,c=0,d=0,e=0;
    for(int i=0;i<n;i++){a+=x[i];c+=y[i];d+=x[i]*x[i];e+=x[i]*y[i];}
    const float den=(float)(n*d-a*a);
    const float slope=den?(float)(n*e-a*c)/den:0;
    *s=slope;
    *b=((float)c-slope*(float)a)/(float)n;
}
static Cap front(const Vision *c,int bg80){
    Cap out={0,0,0};
    int cols=0;
    for(int x=-10;x<=10;x++){
        for(int r=0;r<HF;r++)if(c->fcap[r*CW+x+16]){cols++;break;}
    }
    if(cols<7)return out;
    const int dark_thr=max_i(50,min_i(55,bg80*45/100)), maj_thr=max_i(45,bg80*45/100);
    for(int y=27;y<=96&&!out.score;y++)for(int si=0;si<=10;si++){
        const double s=-.75+(.15000000000000002)*si;
        int n=0,nd=0,ns=0,nm=0,left=0,right=0, probes=0,pl=0,pr=0;
        for(int x=-10;x<=10;x+=2){
            const double p=y+s*x;
            /* Check validity and binary evidence before visiting raw contrast. */
            const int a=cap_i(c,x,p+1),b=cap_i(c,x,p+3),q=cap_i(c,x,p+8.5);
            if(!cap_dark(c,a)||!cap_dark(c,b)||q<0||!c->fuse[q]||cap_dark(c,q)||cap_dark(c,cap_i(c,x,p-2)))continue;
            probes++;pl|=x<=-6;pr|=x>=6;
            const int pre=cap_i(c,x,p-4),far=c->fluma[q];
            const int core=max_i(c->fluma[a],c->fluma[b]);
            const int contrast=(pre>=0?min_i(c->fluma[pre],far):far)-core;
            if(contrast<34)continue;
            n++;left|=x<=-6;right|=x>=6; nd+=core<=dark_thr;ns+=contrast>=62;nm+=core<=maj_thr;
        }
        if(probes>=7&&pl&&pr&&n>=6&&left&&right&&(nd>=2||ns>=7)&&nm*2>n&&n>out.score)
            out=(Cap){y,s,n};
    }
    if(out.score){
        double xx[11],yy[11];int n=0;
        for(int x=-10;x<=10;x+=2){
            int pred=round_i(out.h+out.s*x-28);
            for(int d=-4;d<=4;d++){
                int r=pred+d;if(r<1||r>HF-2)continue;
                int i=r*CW+x+16,before=i-CW;
                if(c->fcap[i]&&c->fcap[i+CW]&&c->fuse[before]&&!c->fcap[before]){
                    xx[n]=x;yy[n++]=r+28;break;
                }
            }
        }
        if(n>=5&&xx[n-1]-xx[0]>=10)fit_front(xx,yy,n,&out.s,&out.h);
        /* A correctly skipped clipped leading edge can still leave the coarse
         * 0.15-slope search at zero. Only for the near-front clipped hypothesis,
         * independently observe the far, dark-to-white edge of the SAME strip.
         * Constant strip width preserves its slope; never infer its distance.
         * Reject interrupted, multi-step and insufficient support. */
        if(out.h<=31.5&&ab(out.s)<.000001){
            int m=0;
            for(int x=-10;x<=10;x+=2){
                int first=-1,rightmost=-1;
                for(int r=0;r<13;r++){
                    int i=r*CW+x+16;
                    if(!c->fuse[i]||!c->fuse[i+CW])continue;
                    if(c->fcap[i]&&!c->fcap[i+CW]&&
                       c->fluma[i+CW]-c->fluma[i]>=36){
                        if(first<0)first=r;
                        rightmost=r;
                    }
                }
                if(first<0||first!=rightmost)continue;
                int i=first*CW+x+16;
                double z=clamp_d((bg80*.55-c->fluma[i])/(c->fluma[i+CW]-c->fluma[i]),0.,1.);
                xx[m]=x;yy[m++]=28+first+z;
            }
            if(m>=7&&xx[m-1]-xx[0]>=14){
                double s2,h2;fit_front(xx,yy,m,&s2,&h2);int ok=1;
                for(int z=0;z<m;z++)if(ab(yy[z]-(h2+s2*xx[z]))>.9)ok=0;
                if(ok&&h2-out.h>=2.5&&h2-out.h<=7.&&ab(s2)<=.75
                   &&ab(s2)*(xx[m-1]-xx[0])>=1.)out.s=s2; /* at least one BEV depth bin across the observed span */
            }
        }
    }
    return out;
}
static void seed(Vision *c,double *dd,double *ss){
    static const double sins[]={-.7002075382,-.5773502692,-.4663076582,-.3639702343,-.2679491924,-.1763269807,-.0874886635,0,.0874886635,.1763269807,.2679491924,.3639702343,.4663076582,.5773502692,.7002075382};
    *dd=c->sd;*ss=c->ss;
    double best=-1e30,bd=*dd,bs=*ss;
    for(int i=0;i<15;i++){
        double s=sins[i],n=spread(s);
        for(int d=-14;d<=14;d+=2){
            double score=-.022*ab(d-c->sd)-1.2*ab(s-c->ss);
            for(int y=29;y<=53;y+=2)for(int side=-1;side<=1;side+=2){
                double x=d+s*y;
                if(black(c,x+side*20*n,y)&&white(c,x+side*14*n,y)&&!black(c,x+side*25.5*n,y))
                    score+=y<=43?2:1;
            }
            if(score>best){best=score;bd=d;bs=s;}
        }
    }
    if(best>=3){*dd=bd;*ss=bs;}
}
static void scan(const Vision *c,double d,double s,double xs[2][H-1]){
    const double n=spread(s);
    const int back=round_i(9.5*n);
    const double radius=29*n;
    for(int r=0;r<H-1;r++){
        int row=r*W;
        double center=d+s*(r+28);
        int at=min_i(max_i(round_i(center+50),c->lo[r]),c->hi[r]);
        for(int side=-1;side<=1;side+=2){
            int p=(side+1)/2;
            xs[p][r]=999;
            for(int j=at;j>=0&&j<W;j+=side)if(c->ink[row+j]){
                const int inner=row+clamp_i(j-side,0,W-1),out=row+clamp_i(j+2*side,0,W-1);
                const int one=row+clamp_i(j+side,0,W-1),far=row+clamp_i(j+back*side,0,W-1);
                if(c->map[inner].valid&&!c->ink[inner]&&(c->ink[out]||(!c->map[out].valid&&c->ink[one]))&&
                    !c->ink[far]&&ab(j-50-center)<radius)xs[p][r]=j-50-.5*side;
                break;
            }
        }
    }
}
static Rail rail(const double xs[H-1],Cap cap){
    Rail ret={0,0,0,0};
    int ri[H-1],n=0,start=0,end,span=cap.score?3:8;
    for(int i=0;i<H-1;i++)if(xs[i]!=999&&(!cap.score||i+28<(float)cap.h+(float)cap.s*(float)xs[i]-.5f))
        ri[n++]=i;
    if(n<4)return ret;
    end=n;
    for(int j=1;j<n&&n>4;j++){
        int d=ri[j]-ri[j-1];
        if(d>8||ab(xs[ri[j]]-xs[ri[j-1]])>1.15*d+1.5){
            if(j-start>=4&&ri[j-1]-ri[start]>=span){end=j;break;}
            start=j;
        }
    }
    int a=ri[start],b=ri[end-1];
    if(end-start<4||b-a<span)return ret;
    int local=max_i(25,a+12);
    double yy[H-1],zz[H-1],s,x;
    n=0;
    for(int j=start;j<end&&ri[j]<=local;j++){
        yy[n]=ri[j]+28-LOOK;zz[n++]=xs[ri[j]];
    }
    if(n<4||yy[n-1]-yy[0]<span)return ret;
    fit_rail(yy,zz,n,&s,&x);
    int kept=0;
    for(int i=0;i<n;i++)if(ab((float)s*(float)yy[i]+(float)x-(float)zz[i])<=2.1f){
        yy[kept]=yy[i];zz[kept++]=zz[i];
    }
    if(kept<4)return ret;
    if(kept<n)fit_rail(yy,zz,kept,&s,&x);
    if(ab(s)>1.12)return ret;
    return (Rail){x,s,(b-a)/2+1,a+28};
}
static Line lane(Rail l,Rail r){
    if(l.points&&r.points){
        const double s=(l.k+r.k)*.5,width=(r.x-l.x)/spread(s);
        if(width>=26&&width<=44&&ab(l.k-r.k)<.44)
            return (Line){.5*(l.x+r.x),s,V250_DUAL,min_i(99,60+3*min_i(l.points,r.points))};
        if(r.near+8<l.near||(r.points>2*l.points&&r.near<=l.near))l.points=0;
        else r.points=0;
    }
    if(l.points||r.points){
        Rail v=l.points?l:r;
        return (Line){v.x+(l.points?18:-18)*spread(v.k),v.k,l.points?V250_SINGLE_LEFT:V250_SINGLE_RIGHT,min_i(88,48+3*v.points)};
    }
    return (Line){0,0,0,0};
}
static int rail_section(const Vision *c,int bg,int y,const double *x,int n,int inside,int far){
    int z[4];
    for(int i=0;i<n;i++){
        int p=gi(x[i],y);
        if((inside&&(x[i]<-50||x[i]>50))||!c->use[p])return 0;
        z[i]=c->luma[p];
    }
    const int core=max_i(z[1],z[2]),flank=far?min_i(z[0],z[3]):z[0];
    return core<=min_i(100,max_i(45,bg*50/100))&&flank>=max_i(65,bg*62/100)&&flank-core>=34;
}
static int near_outlet(const Vision *c,int bg,Line l){
    const double n=spread(l.s)*(l.mode==V250_SINGLE_RIGHT?1:-1);
    int streak=0;
    for(int y=29;y<=53;y+=3){
        const double e=l.e+l.s*(y-LOOK);
        const double x[3]={e+15*n,e+19.5*n,e+21*n};
        streak=rail_section(c,bg,y,x,3,1,0)?streak+1:0;
        if(streak==3)return 1;
    }
    return 0;
}
static int early_right_outlet(const Vision *c,int bg,Line l){
    const double n=spread(l.s);
    int streak=0;
    for(int y=32;y<=53;y+=3){
        const double e=l.e+l.s*(y-LOOK);
        const double x[4]={e+15*n,e+19.5*n,e+21*n,e+26*n};
        streak=rail_section(c,bg,y,x,4,0,1)?streak+1:0;
        if(streak==4)break;
    }
    if(streak!=4)return 0;
    /* The opposite rail must support three consecutive far cross-sections
       at one fixed normal separation. Never accept an isolated right stripe. */
    for(int i=-1;i<=1;i++){
        streak=0;
        for(int y=54;y<=75;y+=3){
            const double e=l.e+l.s*(y-LOOK)-18*n+i*1.5*n;
            const double x[3]={e+2.5*n,e-1.5*n,e-3*n};
            streak=rail_section(c,bg,y,x,3,1,0)?streak+1:0;
            if(streak==3)return 1;
        }
    }
    return 0;
}
/* Positive time and unsigned subtraction keep a single real observation
 * distinct and ordered, including across the 32-bit tick wrap. */
static int fresh(uint32_t now,uint32_t before,uint32_t limit){
    uint32_t dt=now-before;
    return dt!=0&&dt<=limit;
}
static int same_approaching_wall(Cap now,Cap before){
    if(!now.score||!before.score||ab(now.s-before.s)>.15)return 0;
    double step=before.h-now.h;
    return step>=-.9&&step<=9.;
}
static int near_orthogonal(double s,double q){
    return ab(1-s*q)>=2.1445069205*ab(s+q);
}
/* Independent inner RIGHT vertex, never triggered by an isolated stripe:
   genuine dual fitted rails + L-shaped black kernel with contrast on two normals.
   q and h are the fitted outgoing inside tape line y=h+qx. */
static int pixel_dark_pair(const Vision*c,int bg,double x0,double y0,double x1,double y1,double xw,double yw){
    if(!valid_i(c,x0,y0)||!valid_i(c,x1,y1)||!valid_i(c,xw,yw))return 0;
    int i=gi(x0,y0),j=gi(x1,y1),k=gi(xw,yw);
    int core=max_i(c->luma[i],c->luma[j]),wing=c->luma[k];
    return c->use[i]&&c->use[j]&&c->use[k]&&core<=min_i(96,max_i(45,bg/2))&&wing>=max_i(65,bg*62/100)&&wing-core>=38;
}
static Cap inner_l(const Vision*c,int bg,Rail l,Rail r,Line line){
    Cap best={0,0,0};if(line.mode!=V250_DUAL||l.points<5||r.points<5||ab(r.k)>.42)return best;
    double n=spread(r.k);
    for(int y=37;y<=72;y++){double x=r.x+r.k*(y-LOOK);
        int in=0;
        for(int j=4;j<=10;j+=2){double yy=y-j,xx=r.x+r.k*(yy-LOOK);
            if(pixel_dark_pair(c,bg,xx+1.5*n,yy,xx+3*n,yy,xx-2*n,yy))in++;}
        if(in<3)continue;
        /* Refit transverse tangent from actual top edges of the black strip.
           Dark tape of finite width does not determine the tangent by a
           3-slope max score tie. Measure 7 or more depths, reject collinear
           extensions of the inbound rail and keep two visible tape flanks. */
        double xxsum=0,ysum=0,xxsq=0,xysum=0,ys[20],last=y;
        int m=0;
        for(int off=2;off<=20;off++){
            int bestdy=99;double ey=0,xx=x+off;
            for(int dy=-2;dy<=2;dy++){ double z=round_i(last-r.k)+dy;
                if(!pixel_dark_pair(c,bg,xx,z-1.5,xx,z-3.0,xx,z+2))continue;
                if(off>=6&&!pixel_dark_pair(c,bg,xx,z-1.5,xx,z-3.0,xx,z-6))continue;
                /* Step from a black immediately adjacent tap to a white one: localize upper edge to one metric pixel. */
                if(!valid_i(c,xx,z)||!valid_i(c,xx,z-1))continue;
                int dark=c->luma[gi(xx,z-1)],white=c->luma[gi(xx,z+1)];
                if(white-dark<38||dark>min_i(96,max_i(45,bg/2)))continue;
                if((dy<0?-dy:dy)<bestdy){bestdy=(dy<0?-dy:dy);ey=z;}
            }
            if(bestdy==99)break;
            last=ey;ys[m++]=ey;xxsum+=xx;ysum+=ey;xxsq+=xx*xx;xysum+=xx*ey;
        }
        if(m>=5){double q=(m*xysum-xxsum*ysum)/(m*xxsq-xxsum*xxsum);
           if(!near_orthogonal(r.k,q))continue;
           double h=(ysum-q*xxsum)/m,err=0;
           for(int k=0;k<m;k++){double v=ab(ys[k]-h-q*(x+k+2));if(v>err)err=v;}
           if(err<=1.35&&ab(y-h-q*x)<2.5&&m>best.score)best=(Cap){h,q,m};
        }
    }
    return best;
}
/* Same-world outer wall identified by its calibrated 35-36cm separation and
 sighting independent inner L on two frames. Blank frames never emit ENTRY.
 A reacquired wall needs consistent orientation and a bounded feasible distance
 envelope from the last optically observed real wall. No timer creates authority. */
static int secondary_entry(Vision*c,int bg,Cap cap,Rail l,Rail r,Line line,int wall,int amb,uint32_t t){
    Cap inn=inner_l(c,bg,l,r,line);
    /* Compare depth at the inner vertex, not the y intercept: an 0.2
       tangent quantization at x=+20cm must not look like a 4cm depth jump.
       A single ambiguous frame cannot create or erase a 2-frame witness. */
    if(inn.score>=4){
        double xi=r.x+r.k*(inn.h-LOOK); unsigned dt=t-c->prev_inner_ms;
        double d=(c->prev_inner.h-inn.h)+(c->prev_inner.s-inn.s)*xi;
        if(c->prev_inner.score&&dt&&dt<=100&&ab(c->prev_inner.s-inn.s)<.42&&d>=-1.5&&d<=.19*dt+2){
            c->inn_n=2;c->inn=inn;c->inner_ms=t;c->inner_x=xi;
            c->inner_vel=clamp_d(d/dt,0,.17);
        }
        c->prev_inner=inn;c->prev_inner_ms=t;
    }
    if(amb||(!wall&&line.mode&&c->secondary_valid&&t-c->secondary_ms>100))
        c->secondary_valid=0;
    if(!wall||amb)return 0;
    uint32_t dt=t-c->secondary_ms;
    int continued=0;
    if(c->secondary_valid&&dt>0&&dt<=270&&t-c->secondary_open<=620&&ab(c->secondary.s-cap.s)<.30){
        double d=c->secondary.h-cap.h;
        continued=d>=-1.1&&d<=.18*dt+2&&d<=c->secondary_vel*dt+0.00045*dt*dt+3;
        if(continued&&dt>100)continued=d>=c->secondary_vel*dt-.00045*dt*dt-3;
    }
    if(!continued){c->secondary_valid=0;
        if(c->inn_n<2||l.points<4||t-c->inner_ms>420||!near_orthogonal(l.k,cap.s)||
           ab(cap.s-c->inn.s)>.32)return 0;
        double delta=c->inn.h+(c->inn.s-cap.s)*c->inner_x+35.5*spread(cap.s)-cap.h, dtime=t-c->inner_ms;
        if(delta< -3||delta>.18*dtime+4||ab(delta-c->inner_vel*dtime)>4+.00038*dtime*dtime)return 0;
        /* Real transverse wall corroborated by measured physical track
           width, tangent, inward facing incoming rail and credible closure.
           No synthetic extrapolation of a left rail/white floor. */
        c->secondary_valid=1;c->secondary_open=t;c->secondary_vel=c->inner_vel;
    }else if(dt<=95)c->secondary_vel=clamp_d((c->secondary.h-cap.h)/dt,0,.19);
    c->secondary=cap;c->secondary_ms=t;
    return 1;
}

/* Observe both arms extending from the actual corner, not scan()'s
   first ten sampled depths: no inference across glare, blank or cropped pixels. */
static int exterior_join(const Vision*c,int bg,Rail l,Cap w){
 if(l.points<4||!w.score||!near_orthogonal(l.k,w.s))return 0;
 double xx=(l.x-l.k*LOOK+l.k*w.h)/(1-l.k*w.s),yy=w.h+w.s*xx;
 for(int j=3;j<=10;j++){
   double y=yy-j,x=l.x+l.k*(y-LOOK);
   if(!pixel_dark_pair(c,bg,x-1.5,y,x-3,y,x+2,y))return 0;
 }
 for(int j=3;j<=10;j++){
   double x=xx+j,y=w.h+w.s*x;
   if(!pixel_dark_pair(c,bg,x,y+1.5,x,y+3,x,y-2))return 0;
 }
 /* Black cap at the common corner must bridge the two sampled arms. */
 if(!pixel_dark_pair(c,bg,xx-2,yy,xx-2,yy-1.5,xx+2,yy-3))return 0;
 return 1;
}

static int proved_eave_angle(double s,double q){
    /* Direction and independent incoming tangent, not the eave-derived
     * 1/q tangent: the latter would certify every isolated wall. */
    double d=s+q, cross=1-s*q;
    /* 10..60 degree clockwise tangent change. A strip reused as both
     * observations would have near-zero angular separation. */
    return d>0&&cross>=.1763269807*d&&cross<=1.7320508076*d;
}
static int separated_rail(Rail r,Cap cap){
    if(r.points<3||r.near>48)return 0;
    double x=r.x+r.k*(r.near-LOOK);
    return !cap.score||cap.h+cap.s*x-r.near>=5.5;
}
static Line entrance_line(Rail l,Rail r,Cap cap){
    if(!separated_rail(l,cap))l.points=0;
    if(!separated_rail(r,cap))r.points=0;
    return lane(l,r);
}
static Line elbow(Vision *c,Cap cap,Rail left,const double *hits,uint32_t now,int bg){
    Line none={0,0,0,0};
    if(!cap.score||c->pivot||c->timeout){c->elbow.score=0;return none;}
    if(left.points){
        if(near_orthogonal(left.k,cap.s))for(int i=0;i<H-1;i++)if(hits[i]!=999){
            const double y=i+28,gap=cap.h+cap.s*hits[i]-y;
            if(gap>=-2&&gap<=7&&ab(hits[i]-left.x-left.k*(y-LOOK))<=1.75){
                c->elbow=c->elbow_last=cap;c->elbow_ms=c->elbow_last_ms=now;
                c->elbow_limited=0;c->elbow_a=left.x-LOOK*left.k;c->elbow_k=left.k;
                break;
            }
        }
        return none;
    }
    if(!c->elbow.score)return none;
    double s=c->elbow_k,delta=angle(cap.s)-angle(c->elbow.s);
    double advance=c->elbow.h-cap.h*spread(c->elbow.s)/spread(cap.s);
    if(now-c->elbow_ms>320||advance< -1.5||advance>34||ab(delta)>.27||
       cap.h>c->elbow.h+1||!fresh(now,c->elbow_last_ms,90)||
       !same_approaching_wall(cap,c->elbow_last)){c->elbow.score=0;return none;}
    c->elbow_last=cap;c->elbow_last_ms=now;
    /* Far crops retain provenance but are not synthetic steering/lane.
     * Do not extrapolate the anchored tangent over >14 cm. */
    if(cap.h>46||advance>14){c->elbow_limited=1;return none;}
    const double q=(cap.s-c->elbow.s)/(1+cap.s*c->elbow.s);
    const double k=(s-q)/(1+s*q), n=spread(k);
    const double a=(c->elbow_a+s*advance)*n/spread(s);
    if(c->elbow_limited){
        /* An anchor retained beyond the historical cap/advance limits
         * carries brake-only evidence until the incoming arm physically
         * rejoins the same wall on this exposure.  Two real cross sections
         * may suffice even though the full four-hit rail fit is unavailable.
         * Never manufacture PWM/lane recovery from a memorized L alone. */
        int count=0;
        for(int i=0;i<H-1;i++)if(hits[i]!=999){
            double y=i+28, x=hits[i], gap=cap.h+cap.s*x-y;
            if(gap<0||gap>7||ab(x-(a+k*y))>1.75)continue;
            const double xs[3]={x+2*n,x-1.5*n,x-3*n};
            if(rail_section(c,bg,i+28,xs,3,1,0)&&++count==2)break;
        }
        if(count<2)return none;
        c->elbow_limited=0;
    }
    return (Line){a+LOOK*k+18*n,k,V250_SINGLE_LEFT,56};
}
static int inward_white(const Vision *c,double x,double y,double q){
    int n=0;
    for(int d=3;d<=6;d+=3){
        double depth=d/spread(q);
        n+=white(c,x+q*depth,y-depth);
    }
    return n;
}
static Line eave_alias(Vision *c,Cap cap,const double *left,uint32_t ms){
    Line none={0,0,0,0};
    double b=cap.h,q=cap.s;
    if(q<=.34||q>1.25){c->track.score=0;return none;}
    int outlook=0,ok=0;
    for(int x=-4;x<=16;x+=4)outlook+=inward_white(c,x,b+q*x,q);
    if(q>.44){
        int count=0,prev=-100, a=0;
        for(int i=0;i<=H-1;i++){
            int hit=i<H-1&&left[i]!=999&&ab(i+28-b-q*left[i])<=2*spread(q);
            if(hit&&i-prev<=2&&ab(left[i]-left[prev])>6){count=0;prev=i;a=i;continue;}
            if(i==H-1||(hit&&i-prev>2)){
                if(count>=5&&left[prev]>=0){
                    int visible=0;
                    for(int j=a;j<=prev;j++)if(left[j]!=999&&ab(j+28-b-q*left[j])<=2*spread(q))
                        visible+=inward_white(c,left[j],j+28,q);
                    if(outlook>=5||visible>=5){ok=1;break;}
                }
                count=0;a=i;
            }
            if(hit){prev=i;count++;}
        }
    }
    if(!ok&&outlook>=2){
        static const int delta[]={0,1,-1,2,-2,3};
        double x[8],y[8];int n=0;
        for(int xx=2;xx<=23;xx+=3){
            for(int d=0;d<6;d++){
                int r=clamp_i(round_i(b+q*xx-28)+delta[d],1,H-2);
                int i=r*W+xx+50;
                if(c->ink[i]&&c->ink[i+W]&&!c->ink[i-W]&&c->map[i+W].valid&&c->map[i-W].valid){
                    x[n]=xx;y[n++]=r+28;break;
                }
            }
        }
        if(n>=5&&x[0]<=5&&x[n-1]>=14){
            int m=0,ids[8];
            for(int i=0;i<n;i++)if(y[i]>=31)ids[m++]=i;
            if(m>=4&&x[ids[m-1]]-x[ids[0]]>=9){
                for(int i=0;i<m;i++){x[i]=x[ids[i]];y[i]=y[ids[i]];}n=m;
            }
            double sq,bb;
            fit_xy(x,y,n,&sq,&bb);
            if(sq>=.465&&sq<=1.25&&ab(sq-q)<=.18){
                ok=1;
                for(int i=0;i<n;i++)if(ab(y[i]-bb-sq*x[i])>1.5)ok=0;
                if(ok){b=bb;q=sq;}
            }
        }
    }
    if(ok){c->track=(Cap){b,q,1};c->track_ms=ms;}
    else if(!c->track.score||ms-c->track_ms>160||outlook<3||b-c->track.h< -7.5||
            b-c->track.h>1.5||ab(q-c->track.s)>.16){c->track.score=0;return none;}
    double k=1/q;
    return (Line){(LOOK-b)*k+18*spread(k),k,V250_SINGLE_LEFT,ok?72:58};
}
static int recent_eave_entrance(const Vision *c,Cap cap,Line rail,uint32_t ms){
    if(rail.mode)return proved_eave_angle(rail.s,cap.s);
    return c->entrance_valid&&fresh(ms,c->entrance_ms,145)&&
           proved_eave_angle(c->entrance_s,cap.s)&&
           (!c->entrance_cap.score||
            (ab(cap.s-c->entrance_cap.s)<=.19&&
             cap.h-c->entrance_cap.h>=-15&&cap.h-c->entrance_cap.h<=1.25));
}
static Line guarded_eave(Vision *c,Cap cap,const double *hits,Line rail,uint32_t ms,int *ambiguous){
    Line trial=eave_alias(c,cap,hits,ms);
    if(trial.mode){
        const int direct=recent_eave_entrance(c,cap,rail,ms);
        const int continuity=!rail.mode&&fresh(ms,c->proved_alias_ms,200)&&
            fresh(ms,c->proved_alias_last_ms,90)&&
            same_approaching_wall(cap,c->proved_alias_last);
        if(!direct&&!continuity){
            c->track.score=c->proved_alias_last.score=0;
            *ambiguous=1;
            return (Line){0,0,0,0};
        }
        if(direct)c->proved_alias_ms=rail.mode?ms:c->entrance_ms;
        c->proved_alias_last=cap;
        c->proved_alias_last_ms=ms;
    }else c->proved_alias_last.score=0;
    return trial;
}
static double eave_bias(Vision *c,const double *hits,Cap cap,uint32_t ms){
    if(cap.score||c->pivot){c->eave_active=0;return 0;}
    int j[H-1],n=0,i;
    for(i=0;i<H-1;i++)if(hits[i]!=999){
        if(n){
            int d=i-j[n-1];
            if(d>6||ab(hits[i]-hits[j[n-1]])>1.65*d+1)break;
        }
        j[n++]=i;
    }
    if(i==H-1&&n>=15){
        double k0=(hits[j[6]]-hits[j[0]])/(j[6]-j[0]);
        double k1=(hits[j[n-1]]-hits[j[n-7]])/(j[n-1]-j[n-7]);
        double bend=angle(k1)-angle(k0);
        if(bend>=.2792526803&&bend<=.9599310886){c->eave_ms=ms;c->eave_active=1;}
    }
    return c->eave_active?4.5*clamp_d((1900.-(ms-c->eave_ms))/650.,0,1):0;
}
static Line single_guard(Vision *c,Line lane){
    if(!lane.mode||lane.mode==V250_DUAL){
        c->single_n=c->single_pending=c->single.mode=0;
        return lane;
    }
    const int same=c->single.mode==lane.mode;
    if(c->single.mode&&c->single_n==2&&!same&&ab(lane.e-c->single.e)>20&&c->single_pending!=lane.mode){
        c->single_pending=lane.mode;return c->single;
    }
    c->single=lane;c->single_pending=0;c->single_n=same?min_i(c->single_n+1,2):1;
    return lane;
}
static int same_cap(Cap a,Cap b){return a.score&&b.score&&ab(a.h-b.h)<=10&&ab(a.s-b.s)<=.45;}
void v250_vision_missed(void *ctx,uint32_t ms){
    if(!ctx)return;
    Vision *c=ctx;
    c->exit_n=c->single_pending=c->track.score=c->previous.score=c->pending.score=0;
    c->elbow.score=c->elbow_last.score=c->wall.score=c->wall_gap=c->entrance_valid=0;
    c->proved_alias_last.score=c->elbow_limited=0;
    int32_t age=c->pivot?(int32_t)(ms-c->pivot_ms):-1;
    c->geom_lane.mode=c->geom_eave.score=0;c->l_none=c->l_valid=c->secondary_valid=c->inn_n=c->prev_inner.score=c->inn.score=0;c->metric=(V310Metric){0};
    c->dash_y=0;c->reason="missed";
    if(c->pivot&&ms-c->pivot_ms>=2500){c->pivot=0;c->timeout=1;c->reason="piv_hard";}
    c->diag=(v250_diagnostics){0,0,0,-1,age,0,0,0};
}
int v250_vision_diagnostics(const void *ctx,v250_diagnostics *out){
    if(!ctx||!out)return -1;
    *out=((const Vision*)ctx)->diag;return 0;
}
const char *v250_vision_reason(const void *ctx){return ctx?((const Vision*)ctx)->reason:"invalid";}
int v250_vision_configure(void *ctx,int finish,double nose,double pivot_at,uint32_t min_ms,int soft){
    if(!ctx||!(nose>=0&&nose<=28)||!(pivot_at>=0&&pivot_at<=75)||min_ms>=2500)return -1;
    Vision *c=ctx;c->finish=!!finish;c->nose=nose;c->pivot_at=pivot_at;c->pivot_min=min_ms;c->soft_enabled=!!soft;return 0;
}
/* Finish-only polar sampling: legacy rail grid starts at y=28 cm. Never
 * clamp an off-grid coordinate into the first row or call invalid pixels white. */
static int dash_pixel(const uint8_t *p,double x,double y,int cut){
    double den=-0.4678709649390264*x+20.511369912707163*y+1.0;
    double u=(6543.479198823671*x+3484.334087710082*y+2814.0767647679163)/den;
    double v=(-128.08036914661932*x-1726.7713757920285*y+167850.505094306)/den;
    if(u<0||u>=319||v<0||v>=239)return -1;
    int iu=(int)u,iv=(int)v,ix=iu+((u-iu)>=.5),iy=iv+((v-iv)>=.5);
    const uint8_t *uv=p+76800+320*(iy/2)+2*(ix/2);
    int a=uv[1],b=uv[0];
    if((a>=141&&a-b>=19)||(a>=133&&b<=108))return -1;
    return interpolate(p+320*iv+iu,320,(int)((u-iu)*32),(int)((v-iv)*32)) < cut;
}
static int dash_flank(const uint8_t *p,double x,double y,double s,double scale,int cut){
    int n=0,seen=0;
    for(int j=-28;j<=28;j++){double k=.5*j*scale;int z=dash_pixel(p,x+k,y-k*s,cut);
        if(z>=0){seen++;n+=z;}}
    return seen>=40 && 100*n<12*seen;
}
/* Refit inner tape edges at quarter-centimetre precision when the standard
 * 1cm-grid fit clips a real block at the 14cm ROI. The original lane packet
 * is unmodified. A rail requires bright interior and two actual black samples;
 * missing/blue/out-of-view pixels cannot vote. Far rows allow the apparently
 * clipped second rail to constrain its intersection with the nearer dash. */
static int finish_rail(const uint8_t *p,Rail *r,int sign,int cut,double *width){
    double sy=0,sz=0,syy=0,syz=0,sw=0;int n=0,nw=0,first=0,last=0;
    for(int y=35;y<=71;y+=2){double v=y-LOOK,seed=r->x+r->k*v;
        for(int j=-16;j<=16;j++){
            double x=seed+sign*j*.25;
            if(dash_pixel(p,x-sign*.5,y,cut)!=0||dash_pixel(p,x,y,cut)!=1||
               dash_pixel(p,x+sign,y,cut)!=1||dash_pixel(p,x+1.5*sign,y,cut)!=1)continue;
            double z=x-sign*.125;
            n++;if(n==1)first=y;last=y;sy+=v;sz+=z;syy+=v*v;syz+=v*z;
            for(int h=10;h<=29;h++){
                double e=x+h*.25*sign;
                if(dash_pixel(p,e,y,cut)<0)break;
                if(!dash_pixel(p,e,y,cut)){
                    if(!dash_pixel(p,e+sign*.25,y,cut)){sw+=h*.25;nw++;}break;
                }
            }
            break;
        }
    }
    if(n<6||last-first<12)return 0;
    double k=(n*syz-sy*sz)/(n*syy-sy*sy),x=(sz-k*sy)/n;
    if(ab(k-r->k)>.18||ab(x-r->x)>3.)return 0;
    r->x=x;r->k=k;*width=nw>=3?sw/nw:0;return 1;
}
static double finish_dash(const uint8_t *p,Line l,Rail left_r,Rail right_r,int bg,double skew){
    int cut=clamp_i(bg*65/100,45,130);
    for(int row=208;row>=96;row--){double y=row*.25,x=l.e+l.s*(y-LOOK);
        /* The observed inner edges calibrate the transverse metric of this row;
         * mount pitch changes the apparent width of the 36cm lane. Search only
         * its central true 28/36; never sample the black boundary tape. */
        double scale=clamp_d(((right_r.x-left_r.x)+(right_r.k-left_r.k)*(y-LOOK))/(36.*(1+l.s*l.s)),.8,1.2);
        x+=(right_r.x-left_r.x+(right_r.k-left_r.k)*(y-LOOK))*(1./(1.+skew)-.5);
        static const double delta[]={0,.04,-.04,.08,-.08,.12,-.12,.16,-.16};
        for(int h=0;h<9;h++){
        double tilt=l.s+delta[h];
        if(dash_pixel(p,x,y,cut)!=0)continue;
        int mid=0;
        for(int sign=-1;sign<=1;sign+=2){
            double k=sign*5.5*scale;
            mid+=dash_pixel(p,x+k,y-k*tilt,cut)==1;
        }
        if(mid<2)continue;
        int starts[5],ends[5],n=0,last=0,bad=0,left=29,right=-29,missing=0;
        for(int j=-28;j<=28;j++){double k=j*.5*scale;if(skew!=1){double t=.5+j/72.;k=36.*scale*(t/(t+skew*(1-t))-1./(1.+skew));}int z=dash_pixel(p,x+k,y-k*tilt,cut);
            if(z<0){if(left<29)missing=1;continue;}
            if(missing){bad=1;break;}if(j<left)left=j;right=j;
            if(z&&!last){if(n>=5){bad=1;break;}starts[n]=j;ends[n++]=j;}
            if(z)ends[n-1]=j;last=z;
        }
        if(bad||n<3||n>4||right-left<40)continue;
        int full=0;
        for(int i=0;i<n;i++){int w=ends[i]-starts[i]+1;
            /* A centered 36cm official stripe has its outer 45mm blocks
             * clipped to 5mm by the 28cm ROI. Do not require 20mm of a
             * block that lies outside it. Interior blocks must be 2..8cm. */
            int edge=starts[i]==left||ends[i]==right;
            if(w>16||(!edge&&w<4))bad=1;
            if(!edge)full++;
            if(i){int gap=starts[i]-ends[i-1]-1;if(gap<6||gap>14)bad=1;}
        }
        /* Thickness cross-check at actual observed (not assumed) block centres.
         * Required +/-4cm flanks alone pass a 3--5cm bar-code-style emblem. */
        for(int i=0;!bad&&i<n;i++)if(starts[i]!=left&&ends[i]!=right){
            double j=.5*(starts[i]+ends[i]),t=.5+j/72.;
            double k=36.*scale*(t/(t+skew*(1-t))-1./(1.+skew));
            double bx=x+k,by=y-k*tilt;
            if(dash_pixel(p,bx-1.25*l.s,by-1.25,cut)!=0||
               dash_pixel(p,bx+1.25*l.s,by+1.25,cut)!=0)bad=1;
        }
        if(!bad&&full>=1&&dash_flank(p,x-4*l.s,y-4,tilt,scale,cut)&&dash_flank(p,x+4*l.s,y+4,tilt,scale,cut))return y;
        }
    }
    return 0;
}
static double degrees(double slope){return angle(slope)*57.295779513082323;}
int v250_vision_process(void *ctx,const uint8_t *nv21,uint32_t len,uint32_t ms,v250_observation *out){
    if(out)*out=(v250_observation){0,0,0,V250_LOST,0};
    if(!ctx||!nv21||!out||len!=V250_NV21_BYTES){v250_vision_missed(ctx,ms);return -1;}
    Vision *c=ctx;
    int bg=masks(c,nv21), origin=c->pivot;
    uint32_t origin_ms=c->pivot_ms;
    Cap cap=front(c,bg);
    const int has_raw_cap=!!cap.score;
    const double actual=cap.score&&cap.h>c->nose?cap.h-c->nose:0;
    double d,s,hits[2][H-1];
    seed(c,&d,&s);scan(c,d,s,hits);
    int close=cap.score&&actual<=c->pivot_at;
    Rail l=rail(hits[0],cap),r=rail(hits[1],cap);
    Line measured=lane(l,r),entrance=entrance_line(l,r,cap);
    Line eave={0,0,0,0};
    int ambiguous=0;
    if(close&&!c->pivot&&!c->timeout)eave=guarded_eave(c,cap,hits[0],entrance,ms,&ambiguous);
    if(!cap.score||c->pivot)c->track.score=0;
    Line lane_now={0,0,0,0};
    if(eave.mode){cap.score=0;close=0;c->eave_ms=ms;c->eave_active=1;lane_now=eave;}
    else {
        Line approach=elbow(c,cap,l,hits[0],ms,bg);
        lane_now=measured;
        if(!lane_now.mode)lane_now=approach;
        /* A positively joined exterior L breaks this ambiguity; an old
         * transverse strip alone or fabricated eave line cannot. */
        if(ambiguous&&c->elbow.score&&!c->elbow_limited&&c->elbow_last_ms==ms&&
           near_orthogonal(c->elbow_k,cap.s))ambiguous=0;
        if(!lane_now.mode&&!close&&cap.score&&actual<=32&&!c->pivot&&!c->timeout){
            eave=guarded_eave(c,cap,hits[0],entrance,ms,&ambiguous);
            if(eave.mode){cap.score=0;lane_now=eave;c->eave_ms=ms;c->eave_active=1;}
        }
    }
    /* Independent local measurements. They are not motor commands or camera
       timing assumptions. World x is robot-right, y forward. e is observed
       lane centre at 400 mm, clear already subtracts nose-to-axle distance. */
    {
        int joined=0,wall=has_raw_cap&&!eave.mode;
        if(wall&&!ambiguous&&l.points&&near_orthogonal(l.k,cap.s)){
            for(int i=0;i<H-1;i++)if(hits[0][i]!=999){
                double y=28+i, x=hits[0][i], gap=cap.h+cap.s*x-y;
                if(gap>=-2&&gap<=7&&ab(x-l.x-l.k*(y-LOOK))<=1.75){joined=1;break;}
            }
        }
        if(!joined&&wall&&!ambiguous)joined=exterior_join(c,bg,l,cap);
        /* Cache ownership never adds a visible wall to a NONE sample. */
        if(joined){c->observed_l=cap;c->joined_ms=ms;c->l_valid=1;c->l_none=0;}
        else if(c->l_valid&&!ambiguous&&!eave.mode&&ms-c->joined_ms<=350&&fresh(ms,c->last_wall_ms,160)){
            if(!wall){if(++c->l_none>2)c->l_valid=0;}
            else{
                c->l_valid=same_approaching_wall(cap,c->last_wall)&&cap.h<=c->last_wall.h+1.5&&c->observed_l.h-cap.h<=34;
                c->l_none=0;
            }
        }else{c->l_valid=0;c->l_none=0;}
        if(wall){c->last_wall=cap;c->last_wall_ms=ms;}
        Line g=measured;
        /* A lone cross-strip cannot bootstrap cold arming or certify an exit. */
        if(ambiguous)g=(Line){0,0,0,0};
        if(eave.mode)g=eave;
        int supp=g.mode==V250_DUAL?3:g.mode==V250_SINGLE_LEFT?1:g.mode==V250_SINGLE_RIGHT?2:0;
        int secondary=secondary_entry(c,bg,cap,l,r,measured,wall,ambiguous||eave.mode,ms);
        /* Qualify visible outbound stripe ONLY after independent earlier true rail.
           Most importantly, measured.s and 1/cap.s are the SAME stripe, not two votes.
           Keep this physical geometry distinct from legacy camera turn outputs. */
        int diag_eave=0;Line direct_eave={0,0,0,0};
        if(wall&&!ambiguous&&!eave.mode&&actual>21.4&&actual<=88&&cap.s>.44&&cap.s<=1.25&&
           c->geom_lane.mode&&fresh(ms,c->geom_lane_ms,230)&&proved_eave_angle(c->geom_lane.s,cap.s) ){
            const Cap keep=c->track;const uint32_t tk=c->track_ms;c->track.score=0;
            Line actual_edge=eave_alias(c,cap,hits[0],ms);c->track=keep;c->track_ms=tk;
            if(actual_edge.confidence>=65&&actual_edge.mode==V250_SINGLE_LEFT&&near_outlet(c,bg,actual_edge)&&ab(actual_edge.e)<=20){
                direct_eave=actual_edge;

                diag_eave=c->geom_eave.score&&fresh(ms,c->geom_eave_ms,100)&&same_approaching_wall(cap,c->geom_eave);
                c->geom_eave=cap;c->geom_eave_ms=ms;
            }
        }
        if(measured.mode&&!wall&&!eave.mode&&!ambiguous&&near_outlet(c,bg,measured)){
            c->geom_lane=measured;c->geom_lane_ms=ms;c->geom_eave.score=0;
        }
        if(diag_eave){c->l_valid=0;c->l_none=0;wall=0;g=direct_eave;supp=1;}
        int entrance_ok=g.mode&&!ambiguous&&!eave.mode&&!diag_eave&&(!wall||entrance.mode);
        int outlet=entrance_ok&&ab(g.s)<.45&&ab(g.e)<22&&(!wall||actual>c->pivot_at+12);
        int late_only=0;
        if(outlet&&g.mode!=V250_DUAL){
            outlet=near_outlet(c,bg,g);
            if(outlet&&g.mode==V250_SINGLE_RIGHT&&!early_right_outlet(c,bg,g)){
               outlet=0;late_only=1; /* MCU alone knows its real forward-arc age. */
            }
        }
        c->metric=(V310Metric){(int16_t)round_i(g.e*10),(int16_t)round_i(angle(g.s)*1000),
             (int16_t)(wall?round_i(actual*10):0),(uint8_t)supp,(uint8_t)g.confidence,
             (uint8_t)((entrance_ok?1:0)|(wall?2:0)|((eave.mode||diag_eave)?4:0)|(wall&&(c->l_valid||secondary)?8:0)|(outlet?16:0)|(late_only?128:0)),0,(int16_t)(wall?round_i(angle(cap.s)*1000):-32768)};
        double dash=0;
        if(c->finish && lane_now.mode==V250_DUAL && ab(lane_now.s)<.25 && !has_raw_cap && !c->pivot
           && entrance_ok && supp==3){
            dash=finish_dash(nv21,lane_now,l,r,bg,1.);
            if(!dash){
                Rail left=l,right=r;double wl=0,wr=0;int cut=clamp_i(bg*65/100,45,130);
                if(finish_rail(nv21,&left,-1,cut,&wl)&&finish_rail(nv21,&right,1,cut,&wr)){
                    Line loc=lane(left,right);
                    if(loc.mode==V250_DUAL&&ab(loc.s)<.25){
                        double skew=(wl>0&&wr>0)?clamp_d(root(wr/wl),.85,1.18):1.;
                        dash=finish_dash(nv21,loc,left,right,bg,skew);
                    }
                }
            }
        }
        if(dash>=24 && dash<=44 && c->dash_y>=dash+0.5 && c->dash_y-dash<=15)c->metric.flags|=64;
        c->dash_y=dash;
    }
    Line raw_lane=lane_now;
    double clear=cap.score?actual:(lane_now.mode?(75.-c->nose):0);
    if(!c->pivot&&!close&&!c->timeout)lane_now=single_guard(c,lane_now);
    else if(c->single.mode)c->single_n=c->single_pending=c->single.mode=0;
    double bias=lane_now.mode?eave_bias(c,hits[0],cap,ms):0;
    if(lane_now.mode){
        c->sd=clamp_d(lane_now.e-LOOK*lane_now.s,-14,14);c->ss=clamp_d(lane_now.s,-.75,.75);
    }
    Line result={0,0,V250_LOST,0};
    const char *why=eave.mode?"eave_sup":ambiguous?"eave_guard":"ok";
    if(c->pivot){
        uint32_t age=ms-c->pivot_ms;
        if(age>=2500){c->pivot=0;c->timeout=1;c->exit_n=0;why="piv_hard";}
        else {
            int near=cap.score&&clear<=c->pivot_at+12;
            if(age<c->pivot_min)why="piv_min";
            else if(near)why="piv_cap";
            else if(!lane_now.mode)why="piv_nolane";
            else if(ab(lane_now.s)>=.45||ab(lane_now.e)>=22)why="piv_gate";
            else if(lane_now.mode!=V250_DUAL&&
                    (!near_outlet(c,bg,lane_now)||(age<500&&lane_now.mode==V250_SINGLE_RIGHT&&!early_right_outlet(c,bg,lane_now)))){
                c->exit_n=0;why="piv_stripe";result=(Line){0,0,V250_PIVOT_RIGHT,85};
                goto complete;
            }else{
                if(++c->exit_n==2){c->pivot=0;why="piv_exit2";}
                else why="piv_exit1";
                result=lane_now;goto complete;
            }
            int soft=c->soft_enabled&&c->exit_n==1&&!near&&!c->soft_used;
            c->exit_n=0;
            if(soft){c->soft_used=1;why="piv_softdrop";}
            else result=(Line){0,0,V250_PIVOT_RIGHT,85};
        }
    }else if(c->timeout&&(cap.score||!lane_now.mode)){why="to_hold";}
    else {
        c->timeout=0;
        if(!ambiguous&&cap.score&&clear>0&&clear<=c->pivot_at){
            const Cap here={clear,cap.s,cap.score};
            const int fast=c->previous.score&&c->previous.h<=32&&fresh(ms,c->prev_ms,90)&&
                           same_cap(here,c->previous);
            const int bridge=c->wall_gap&&fresh(ms,c->wall_ms,90)&&
                             c->wall.h>c->pivot_at&&c->wall.h<=32&&
                             same_approaching_wall(here,c->wall)&&here.h<=c->wall.h;
            if(fast||bridge||(fresh(ms,c->pending_ms,100)&&same_cap(here,c->pending))){
                c->pivot=1;c->pivot_ms=ms;c->exit_n=0;c->pending.score=0;c->soft_used=0;
                result=(Line){0,0,V250_PIVOT_RIGHT,85};
                why=bridge&&!fast?"cap_close_bridge":"cap_close";
                goto complete;
            }
            c->pending=here;c->pending_ms=ms;why="cap_wait2";
        }else c->pending.score=0;
        if(!lane_now.mode){
            c->sd=c->ss=0;
            if(!eave.mode&&why[0]=='o')
                why=(c->elbow.score&&c->elbow_limited&&c->elbow_last_ms==ms)?"elbow_brake":"nolane";
        }
        result=lane_now;result.e-=bias*spread(result.s);
    }
complete:
    c->previous=(Cap){clear,cap.s,result.mode&&!ambiguous&&clear>0?cap.score:0};
    c->prev_ms=ms;
    if(origin||c->pivot||c->timeout||result.mode==V250_FINISH){
        c->wall_gap=c->wall.score=c->entrance_valid=c->elbow.score=c->proved_alias_last.score=c->elbow_limited=0;
    }else{
        if(entrance.mode&&!ambiguous&&!eave.mode){
            c->entrance_s=entrance.s;c->entrance_valid=1;c->entrance_ms=ms;
            c->entrance_cap=cap;
        }
        const Cap seen={clear,cap.s,cap.score};
        const int valid_wall=!ambiguous&&!eave.mode&&cap.score&&clear>0&&clear<=32;
        const int proxy=valid_wall&&!result.mode&&!c->wall_gap&&
                        clear>c->pivot_at&&fresh(ms,c->wall_ms,90)&&
                        same_approaching_wall(seen,c->wall)&&clear<=c->wall.h;
        if(valid_wall&&(proxy||(measured.mode&&result.mode&&measured.confidence>=56))){
            c->wall=seen;c->wall_ms=ms;c->wall_gap=proxy;
        }else c->wall_gap=c->wall.score=0;
    }
    c->reason=why;
    c->diag=(v250_diagnostics){actual,raw_lane.e,degrees(raw_lane.s),bg,
        (origin||c->pivot)?(int32_t)(ms-(origin?origin_ms:c->pivot_ms)):-1,c->exit_n,has_raw_cap,!!raw_lane.mode};
    *out=(v250_observation){result.e,degrees(result.s),clear,result.mode,result.confidence};
    return 0;
}

uint32_t v310_ctx_size(void){return sizeof(Vision);}
uint32_t v310_abi(void){return 0x31001;}
void v310_reset(void *v){v250_vision_reset(v);}
void v310_missed(void *v,uint32_t ms){v250_vision_missed(v,ms);}
int v310_process(void *v,const uint8_t *p,uint32_t n,uint32_t ms,V310Metric *o){
    if(!v||!o)return -1;
    v250_observation aux;int r=v250_vision_process(v,p,n,ms,&aux);
    *o=((Vision*)v)->metric;return r;
}
