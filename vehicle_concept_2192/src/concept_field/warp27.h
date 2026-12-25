/* C99 批量计算两侧观测重投影。语义与 Support.residuals 逐样本参照实现保持一致。
 * 仅输入相机帧、标线和里程计，输出 2x11 残差；此处完全不访问命令、类别或安全出口。 */
#include <stdint.h>
#include <stdlib.h>
typedef uint8_t px27;
typedef struct {double i,j,v;} sample27;

static inline int clamp27(int x,int edge){return x<0?0:(x>=edge?edge-1:x);}

static inline void pix27(const px27 *src,float x,float y,int *val){
    /* OpenCV 的 32 格双线性插值，8 位饱和并复制最外一排。 */
    const int ix=(int)lrintf(fmaxf(0.f,fminf(x,639.f))*32.f);
    const int iy=(int)lrintf(fmaxf(0.f,fminf(y,359.f))*32.f);
    const int u=ix>>5,v=iy>>5,x1=(u<639?3:0),y1=(v<359?1920:0);
    const int dx=ix&31,dy=iy&31;
    const px27 *a=src+3*(640*v+u);
    for(int i=0;i<3;i++){
        int top=a[i]*(32-dx)+a[x1+i]*dx, bot=a[y1+i]*(32-dx)+a[y1+x1+i]*dx;
        val[i]=(top*(32-dy)+bot*dy+512)>>10;
    }
}
static inline double query27(const px27 *src,float x,float y){
    int v[3];pix27(src,x,y,v);
    return (v[0]+v[1]+v[2])/3.;
}

static void register27(const px27 *image,const px27 *ref,const double *m,const int *box,
                       const double *cam,float *off){
    const int l=box[0],t=box[1],r=box[2],b=box[3];
    const int width=MAX(r-l,b-t),step=MAX(2,(width+17)/18),pad=MAX(14,MIN(38,width));
    const double fx=cam[0],fy=cam[1],cx=cam[2],cy=cam[3],hh=cam[4];
    sample27 samples[4096];
    int n=0;
    off[0]=off[1]=0.f;
    for(int v=MAX((int)cy+1,t-pad);v<MIN(359,b+pad);v+=step){
        double pz=(v-cy)/(fy*hh);
        for(int u=MAX(1,l-pad);u<MIN(639,r+pad);u+=step){
            if(u>=l-3&&u<r+3&&v>=t-3&&v<b+3)continue;
            double y=(cx-u)/fx;
            double a=MAX(1.e-6,m[0]+m[1]*y+m[2]*pz);
            double z=m[3]+m[4]*y+m[5]*pz;
            float col=(float)((cx*a-fx*z)/a),row=(float)((cy*a+fy*hh*pz)/a);
            if(col>2&&col<637&&row>2&&row<357&&n<4096){
                const px27* p=image+3*(v*640+u);
                samples[n++]=(sample27){col,row,(float)((p[0]+p[1]+p[2])/3.)};
            }
        }
    }
    if(n<20)return;
    for(int iter=0;iter<2;iter++){
        const double lambda=14.*14./(.8*.8);
        double a=lambda,b0=0.,d=lambda,rx=-lambda*off[0],ry=-lambda*off[1];
        for(int i=0;i<n;i++){
            const float x=(float)samples[i].i+off[0],y=(float)samples[i].j+off[1];
            double residual=samples[i].v-query27(ref,x,y);
            double u=(query27(ref,x+1,y)-query27(ref,x-1,y))*.5;
            double v=(query27(ref,x,y+1)-query27(ref,x,y-1))*.5;
            double w=1./(1.+residual*residual/784.);
            a+=w*u*u;b0+=w*u*v;d+=w*v*v;
            rx+=w*residual*u;ry+=w*residual*v;
        }
        double det=a*d-b0*b0;
        double u=(d*rx-b0*ry)/det,v=(a*ry-b0*rx)/det;
        double norm=fmax(1.,sqrt(u*u+v*v));
        off[0]=(float)(off[0]+u/norm);
        off[1]=(float)(off[1]+v/norm);
    }
}
typedef struct { double n,s,s2,label,cross; } alignment27;
static inline void add27(alignment27 *p,int b,int g,int r,int on){
    double y=.114*b+.587*g+.299*r;
    p->n+=1.;p->s+=y;p->s2+=y*y;p->label+=on;p->cross+=on*y;
}
static double ratio27(const alignment27 *p){
    if(p->label<=0.)return 0.;
    double a=p->cross-p->label*p->s/p->n;
    return a*a/((p->s2-p->s*p->s/p->n+64.*p->n)*(p->label-p->label*p->label/p->n+.0001));
}
/* 与 GaussianBlur(5,5,0) 的二项式核一致，边缘用 REFLECT_101。 */
static inline int mirror27(int i,int n){return i<0?-i:(i>=n?2*n-2-i:i);}
static double pooled27(int width,int height,const double plane[6][44*44]){
    double tmp[44*44],original[44*44],mom=0.,mean=0.,other=.5,best=0.;
    int n=width*height;
    for(int k=0;k<6;k++){
        double sum=0.,m2=0.,dot=0.;
        for(int y=0;y<height;y++)for(int x=0;x<width;x++){
            const double *p=plane[k]+width*y;
            tmp[y*width+x]=(6.*p[x]+4.*(p[mirror27(x-1,width)]+p[mirror27(x+1,width)])+
                p[mirror27(x-2,width)]+p[mirror27(x+2,width)])/16.;
        }
        for(int y=0;y<height;y++){
            const double *a=tmp+mirror27(y-2,height)*width,*b=tmp+mirror27(y-1,height)*width;
            const double *c=tmp+y*width,*d=tmp+mirror27(y+1,height)*width,*e=tmp+mirror27(y+2,height)*width;
            for(int x=0;x<width;x++){
                double val=(a[x]+4.*(b[x]+d[x])+6.*c[x]+e[x])/16.;
                sum+=val;m2+=val*val;
                if(k==0)original[y*width+x]=val;
                else dot+=val*original[y*width+x];
            }
        }
        double m=fmax(0.,m2-sum*sum/n)+n;
        if(k==0){mean=sum/n;mom=m;continue;}
        double cov=fmax(0.,dot-mean*sum),r2=cov*cov/(m*mom);
        if(k==1)best=r2;else other=fmax(other,r2);
    }
    return .5*fmin(64.,n/25.)*log((1.-other)/(1.-best));
}
int plane27(const int *box,const double *cam,const px27 *image,const px27 *paint,
            const px27 *ref0,const px27 *prev0,const px27 *ref1,const px27 *prev1,
            const double *poses,double *result){
    if(!image||!ref0||!ref1||!result||!poses||!box||!cam)return -1;
    int a=box[0],b=box[1],c=box[2],d=box[3];
    int w=MIN(c-a,44),h=MIN(d-b,44),size=w*h;
    const double fx=cam[0],fy=cam[1],cx=cam[2],cy=cam[3],hh=cam[4];
    if(a<0||b<0||c>640||d>360||w<=0||h<=0||(c-a)*(d-b)<32||d<=cy||box[4]<=cy)return 0;
    if(!isfinite(fx+fy+cx+cy+hh)||fx<=0.||fy<=0.||hh<=cam[8]||cy<0.||cy>=360.)return -1;
    double depth=fy*hh/(box[4]-cy);
    double sum[3]={0},sum2[3]={0},uu[44],vv[44],loss[256];
    int col[44],row[44],seen=0;
    alignment27 cur={0};
    for(int u=0;u<w;u++){
        uu[u]=a+u*((c-1-a)/(double)MAX(1,w-1));col[u]=clamp27((int)lrint(uu[u]),640);
    }
    for(int v=0;v<h;v++){
        vv[v]=b+v*((d-1-b)/(double)MAX(1,h-1));row[v]=clamp27((int)lrint(vv[v]),360);
        if(vv[v]>cy)seen+=w;
        for(int u=0;u<w;u++){
            int id=640*row[v]+col[u];const px27 *p=image+3*id;
            for(int ch=0;ch<3;ch++){sum[ch]+=p[ch];sum2[ch]+=p[ch]*p[ch];}
            if(paint)add27(&cur,p[0],p[1],p[2],paint[id]!=0);
        }
    }
    if(seen*4<3*size)return 0;
    double texture=0.;
    for(int ch=0;ch<3;ch++)texture+=sum2[ch]-sum[ch]*sum[ch]/size;
    texture/=3.*size;
    if(texture<=1.e-6)return 0;
    for(int j=0;j<256;j++)loss[j]=log1p(j*j/196.);
    double contrast_factor=texture/(texture+196.);
    double cur_corr=ratio27(&cur);
    for(int i=0;i<2;i++){
        const px27 *ref=i?ref1:ref0,*past=i?prev1:prev0;
        const double *m=poses+10*i;
        if(!isfinite(m[0]+m[1]+m[2]+m[3]+m[4]+m[5]))return -1;
        float shift[2];register27(image,ref,m,box,cam,shift);
        double plane[6][44*44];
        double error[5]={0},sw=0.;int valid=0,bad=0,agreed=0;
        alignment27 alignment={0};
        double sx=0.,sx2=0.,sy[5]={0},sy2[5]={0},sxy[5]={0},count=0.;
        for(int v=0;v<h;v++)for(int u=0;u<w;u++){
            const int id=row[v]*640+col[u];
            const px27 *now=image+3*id;
            plane[0][v*w+u]=(now[0]+now[1]+now[2])/3.;
            double rel=(cx-uu[u])/fx,base=m[0]+m[1]*rel,side=m[3]+m[4]*rel;
            int first[3]={0},dev[5],contrast=0,use=0;
            for(int q=0;q<5;q++){
                double pz=q==4?1./depth:(vv[v]-cy)/(fy*(hh-cam[5+q]));
                double z=base+m[2]*pz;
                double div=fmax(1.e-6,z);
                double ox=(cx*z-fx*(side+m[5]*pz))/div+shift[0];
                double oy=(cy*z+(vv[v]-cy))/div+shift[1];
                int color[3];pix27(ref,(float)ox,(float)oy,color);
                plane[q+1][v*w+u]=(color[0]+color[1]+color[2])/3.;
                dev[q]=0;int dc=0;
                for(int ch=0;ch<3;ch++){
                    dev[q]=MAX(dev[q],abs(color[ch]-(int)now[ch]));
                    if(q==0)first[ch]=color[ch];
                    else dc=MAX(dc,abs(color[ch]-first[ch]));
                }
                if(q==0){
                    use=vv[v]>cy&&ox>=1&&ox<=638&&oy>=1&&oy<=358;
                    if(use){valid++;bad+=dev[q]>40;}
                    if(cur_corr>0.&&past){
                        int ix=ox>=-1.&&ox<=640.?(int)lrintf((float)ox):-1;
                        int iy=oy>=-1.&&oy<=360.?(int)lrintf((float)oy):-1;
                        int refmark=(ix>=0&&ix<640&&iy>=0&&iy<360)?past[640*iy+ix]!=0:0;
                        agreed+=refmark&&(paint[id]!=0);
                        add27(&alignment,color[0],color[1],color[2],refmark);
                    }
                    if(!use)break;
                }else contrast+=dc;
                if(uu[u]>a+.08*(c-a) && uu[u]<a+.92*(c-a) &&
                   vv[v]>b+.08*(d-b) && vv[v]<b+.80*(d-b)){
                    double curr=(now[0]+now[1]+now[2])/3.;
                    double before=(color[0]+color[1]+color[2])/3.;
                    if(!q){sx+=curr;sx2+=curr*curr;count+=1.;}
                    sy[q]+=before;sy2[q]+=before*before;sxy[q]+=before*curr;
                }
            }
            if(!use)continue;
            double weight=contrast/(contrast+56.)*contrast_factor;
            sw+=weight;
            for(int q=0;q<5;q++)error[q]+=weight*loss[dev[q]];
        }
        if(valid*4<3*size)return 0;
        double *e=result+i*11;
        e[10]=(valid==size&&w>=5&&h>=5)?pooled27(w,h,plane):-100.;
        e[9]=0.;
        if(count>0.){
            double s1=sx2-sx*sx/count,r0=0.,other=.5;
            for(int q=0;q<5;q++){
                double s2=sy2[q]-sy[q]*sy[q]/count;
                double cov=fmax(0.,sxy[q]-sy[q]*sx/count);
                double r2=cov*cov/((s1+.10*count)*(s2+.10*count));
                if(q)other=fmax(other,r2);else r0=r2;
            }
            e[9]=.5*fmin(64.,count/25.)*log((1.-other)/(1.-r0));
        }
        for(int q=0;q<4;q++)e[q]=error[q]/(sw+1.e-6);
        e[4]=sw/size;e[5]=(bad+.5*(size-valid))/size;e[6]=m[9];e[7]=error[4]/(sw+1.e-6);
        e[8]=sqrt(cur_corr*ratio27(&alignment))*2.*agreed/fmax(cur.label+alignment.label,1.);
    }
    return 1;
}
