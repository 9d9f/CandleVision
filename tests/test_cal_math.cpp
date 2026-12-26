#include <cstdio>
#include <cmath>
#include <cstdlib>
static bool solve3(double Ax,double Ay,double Az,double Bx,double By,double Bz,double Cx,double Cy,double Cz,double dx,double dy,double dz,double&ox,double&oy,double&oz){
    double m[3][4]={{Ax,Ay,Az,dx},{Bx,By,Bz,dy},{Cx,Cy,Cz,dz}};
    for(int col=0;col<3;++col){int pv=col;double best=std::fabs(m[col][col]);
        for(int r=col+1;r<3;++r)if(std::fabs(m[r][col])>best){best=std::fabs(m[r][col]);pv=r;}
        if(best<1e-12)return false;
        if(pv!=col)for(int k=0;k<4;++k){double t=m[col][k];m[col][k]=m[pv][k];m[pv][k]=t;}
        double piv=m[col][col];for(int k=0;k<4;++k)m[col][k]/=piv;
        for(int r=0;r<3;++r)if(r!=col){double fa=m[r][col];for(int k=0;k<4;++k)m[r][k]-=fa*m[col][k];}}
    ox=m[0][3];oy=m[1][3];oz=m[2][3];return true;}
struct Pt{double x,y;};
int main(){
    double a=0.05,b=-0.01,c=10,d=0.02,e=0.05,f=-5;
    Pt P[5]={{0,0},{100,0},{0,100},{320,240},{-50,80}};
    double Sx=0,Sy=0,Sx2=0,Sy2=0,Sxy=0,Sux=0,Suy=0,Su1x=0,Su1y=0,Su2x=0,Su2y=0;int n=5;
    for(int i=0;i<n;i++){double x=P[i].x,y=P[i].y;double u1=a*x+b*y+c,u2=d*x+e*y+f;
        Sx+=x;Sy+=y;Sx2+=x*x;Sy2+=y*y;Sxy+=x*y;Su1x+=u1*x;Su1y+=u1*y;Su2x+=u2*x;Su2y+=u2*y;Sux+=u1;Suy+=u2;}
    double A,B,C,D,E,F;
    if(!solve3(Sx2,Sxy,Sx,Sxy,Sy2,Sy,Sx,Sy,(double)n,Su1x,Su1y,Sux,A,B,C)){printf("FAIL solve\n");return 1;}
    solve3(Sx2,Sxy,Sx,Sxy,Sy2,Sy,Sx,Sy,(double)n,Su2x,Su2y,Suy,D,E,F);
    printf("fit: %.4f %.4f %.4f / %.4f %.4f %.4f\n",A,B,C,D,E,F);
    double me=0;
    for(int i=0;i<n;i++){double ex=std::fabs((A*P[i].x+B*P[i].y+C)-(a*P[i].x+b*P[i].y+c));
        double ey=std::fabs((D*P[i].x+E*P[i].y+F)-(d*P[i].x+e*P[i].y+f));
        if(ex>me)me=ex; if(ey>me)me=ey;}
    printf("max err=%.8f %s\n",me,me<1e-6?"PASS":"FAIL");
    // 逆变换检查
    double det=A*E-B*D; double ix=(E/det),iy=(-B/det),jx=(-D/det),jy=(A/det);
    double tx=-(ix*C+iy*F),ty=-(jx*C+jy*F);
    double mx=12.3,my=-4.5; double px=ix*mx+iy*my+tx, py=jx*mx+jy*my+ty;
    double bx=A*px+B*py+C, by=D*px+E*py+F;
    printf("roundtrip err=%.8f %s\n",std::hypot(bx-mx,by-my),std::hypot(bx-mx,by-my)<1e-6?"PASS":"FAIL");
    return (me<1e-6 && std::hypot(bx-mx,by-my)<1e-6)?0:1;}
