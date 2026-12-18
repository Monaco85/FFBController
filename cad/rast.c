#include <stdio.h>
#include <stdlib.h>
#include <math.h>
#define W 1400
#define H 1000
#define SS 2
int main(int argc,char**argv){float AZ=atof(argv[1]),EL=atof(argv[2]),ZO=atof(argv[3]),SCL=atof(argv[4]);FILE*f=fopen("tris.bin","rb");fseek(f,0,2);long n=ftell(f)/(12*4);rewind(f);float*d=malloc(n*48);fread(d,48,n,f);
int w=W*SS,h=H*SS;float*z=malloc(sizeof(float)*w*h);float*im=calloc(w*h*3,4);for(int i=0;i<w*h;i++){z[i]=-1e9;im[i*3]=im[i*3+1]=im[i*3+2]=245;}
float az=AZ*M_PI/180,el=EL*M_PI/180;float L[3]={-0.4,-0.6,0.7};float ln=sqrtf(L[0]*L[0]+L[1]*L[1]+L[2]*L[2]);for(int k=0;k<3;k++)L[k]/=ln;
float sc=SCL*SS;
for(long t=0;t<n;t++){float*p=d+t*12;float v[3][3],q[3][3];
 for(int k=0;k<3;k++){float x=p[k*3],y=p[k*3+1],zz=p[k*3+2]-ZO;
  float x1=x*cosf(az)-y*sinf(az),y1=x*sinf(az)+y*cosf(az);
  float y2=y1*cosf(el)-zz*sinf(el),z2=y1*sinf(el)+zz*cosf(el);
  v[k][0]=x;v[k][1]=y;v[k][2]=zz;q[k][0]=w/2+x1*sc;q[k][1]=h/2-z2*sc;q[k][2]=-y2;}
 float a[3]={v[1][0]-v[0][0],v[1][1]-v[0][1],v[1][2]-v[0][2]},b[3]={v[2][0]-v[0][0],v[2][1]-v[0][1],v[2][2]-v[0][2]};
 float nx=a[1]*b[2]-a[2]*b[1],ny=a[2]*b[0]-a[0]*b[2],nz=a[0]*b[1]-a[1]*b[0];float nl=sqrtf(nx*nx+ny*ny+nz*nz)+1e-12;nx/=nl;ny/=nl;nz/=nl;
 float s=0.35+0.65*fabsf(nx*L[0]+ny*L[1]+nz*L[2]);
 int x0=fmaxf(0,floorf(fminf(q[0][0],fminf(q[1][0],q[2][0])))),x1=fminf(w-1,ceilf(fmaxf(q[0][0],fmaxf(q[1][0],q[2][0]))));
 int y0=fmaxf(0,floorf(fminf(q[0][1],fminf(q[1][1],q[2][1])))),y1=fminf(h-1,ceilf(fmaxf(q[0][1],fmaxf(q[1][1],q[2][1]))));
 float den=(q[1][1]-q[2][1])*(q[0][0]-q[2][0])+(q[2][0]-q[1][0])*(q[0][1]-q[2][1]);if(fabsf(den)<1e-9)continue;
 for(int yy=y0;yy<=y1;yy++)for(int xx=x0;xx<=x1;xx++){float px=xx+.5,py=yy+.5;
  float l0=((q[1][1]-q[2][1])*(px-q[2][0])+(q[2][0]-q[1][0])*(py-q[2][1]))/den;
  float l1=((q[2][1]-q[0][1])*(px-q[2][0])+(q[0][0]-q[2][0])*(py-q[2][1]))/den;float l2=1-l0-l1;
  if(l0<0||l1<0||l2<0)continue;float zz=l0*q[0][2]+l1*q[1][2]+l2*q[2][2];int i=yy*w+xx;
  if(zz>z[i]){z[i]=zz;im[i*3]=p[9]*s;im[i*3+1]=p[10]*s;im[i*3+2]=p[11]*s;}}}
FILE*o=fopen("komplett.ppm","wb");fprintf(o,"P6 %d %d 255\n",W,H);
for(int y=0;y<H;y++)for(int x=0;x<W;x++)for(int c=0;c<3;c++){float acc=0;for(int dy=0;dy<SS;dy++)for(int dx=0;dx<SS;dx++)acc+=im[((y*SS+dy)*w+x*SS+dx)*3+c];fputc((int)fminf(255,acc/(SS*SS)),o);}
fclose(o);return 0;}
