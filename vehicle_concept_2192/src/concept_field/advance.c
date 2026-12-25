/* 与 race27 的离散化、候选速度、转向限幅及矩形扫掠等价。禁止使用 fast-math。 */
#include <math.h>
#include <stddef.h>
#define MAX(a,b) ((a) > (b) ? (a) : (b))
#define MIN(a,b) ((a) < (b) ? (a) : (b))

#include "warp27.h"
int concept_api(void){return 27704;}

static inline double bound(double a,double lo,double hi){
    return MAX(lo,MIN(a,hi));
}
static inline double at(const double *z,int index,int dim,double t){
    return z[index*dim]+(z[(index+1)*dim]-z[index*dim])*t;
}

/* 第一个动作在 Python 侧解出，保留完全相同的底层关节/轮速约束。 */
int advance(int n,int m,int k,const double *road,const double *meta,
            const double *cfg,double *x,double *y,double *h){
    if(n<1||m<2||k<2) return 0;
    const double room=cfg[0], half=cfg[1], tv=cfg[2],tr=cfg[3],lead=cfg[4];
    const double ax=cfg[6],ay=cfg[7],az=cfg[8],ca=cos(az),sa=sin(az);
    for(int j=0;j<n;++j){
        const double *par=meta+11*j;
        const double dt=par[0],target=par[1],lo=par[2],hi=par[3],look=par[4],off=par[5];
        double v=par[6],r=par[7],kept=par[8];
        const double av=par[9],ar=par[10];
        int index=0;
        for(int i=1;i<m-1;++i){
            size_t a=(size_t)j*m+i;
            double X=x[a],Y=y[a],H=h[a],ch=cos(H),sh=sin(H);
            double q=MIN(X+look*ch,road[4*(k-1)]);
            while(index<k-2 && road[4*(index+1)]<q)++index;
            while(index>0 && road[4*index]>q)--index;
            double w=bound((q-road[4*index])/(road[4*(index+1)]-road[4*index]),0.,1.);
            double base=at(road+1,index,4,w),left=at(road+2,index,4,w),right=at(road+3,index,4,w);
            double space=MAX(0.,(off>0.?left-base:base-right)-half-.05);
            double dx=q-X,dy=base+off*MIN(1.,space/MAX(fabs(off),room))-Y;
            double curvature=2.*(dy*ch-dx*sh)/MAX(.7,dx*dx+dy*dy);
            if(cfg[5]>.5 && off==0.){
                double u=ax-X,b=ay-Y,front=u*ca+b*sa;
                if(front>-.65){
                    double extra=MAX(0.,2.25-front);
                    u+=extra*ca;b+=extra*sa;
                    double heading=atan2(b,u)-H,dist=hypot(u,b);
                    curvature=(6.*heading-2.*(az-H))/MAX(2.25,dist);
                }
            }
            double rate=bound(MAX(v,.75*target)*curvature,lo,hi);
            rate=dx>.56*look ? bound(rate+lead*(rate-r),lo,hi) : kept;
            double v2=v+av*(target-v),r2=r+ar*(rate-r);
            double turn=rate*dt-tr*(r2-r),ds=target*dt-tv*(v2-v);
            x[a+1]=X+cos(H+.5*turn)*ds;
            y[a+1]=Y+sin(H+.5*turn)*ds;
            h[a+1]=H+turn;
            v=v2;r=r2;kept=rate;
        }
    }
    return 1;
}

static inline double d2(double x,double y,double back,double front,double width){
    const double a=MAX(0.,MAX(-back-x,x-front)),b=MAX(0.,fabs(y)-width);
    return a*a+b*b;
}
int sweep(int n,int m,double back,double front,double width,const double *a,
          const double *b,const double *h,const double *pad,double *gap){
    if(n<1||m<2)return 0;
    for(int i=0;i<n;++i){
        size_t k=(size_t)i*m;
        double prev=d2(a[k],b[k],back,front,width);
        gap[k]=MIN(gap[k],sqrt(prev)-pad[k]);
        for(int j=1;j<m;++j){
            ++k;
            double u=a[k-1],w=b[k-1],du=a[k]-u,dw=b[k]-w;
            double dd=du*du+dw*dw;
            double den=MAX(1.e-9,dd);
            double now=d2(a[k],b[k],back,front,width);
            double sq=MIN(prev,now);
            for(int s=0;s<4;++s){
                double p=(s&2)?front:-back,q=(s&1)?width:-width;
                double z=bound(((p-u)*du+(q-w)*dw)/den,0.,1.);
                double dx=u+du*z-p,dy=w+dw*z-q;
                sq=MIN(sq,dx*dx+dy*dy);
            }
            double rx=fabs(du)>1.e-10?du:1.e-10,ry=fabs(dw)>1.e-10?dw:1.e-10;
            double x0=(-back-u)/rx,x1=(front-u)/rx,y0=(-width-w)/ry,y1=(width-w)/ry;
            if(MAX(0.,MAX(MIN(x0,x1),MIN(y0,y1)))<=MIN(1.,MIN(MAX(x0,x1),MAX(y0,y1))))sq=0.;
            const double yaw=fabs(h[k]-h[k-1]),bend=yaw*(.25*sqrt(den)+.13*yaw);
            double margin=sqrt(sq)-bend-pad[k];
            gap[k]=MIN(gap[k],margin);prev=now;
        }
    }
    return 1;
}
