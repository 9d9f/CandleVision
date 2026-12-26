// 纯 C++ 数学自检（不依赖 Qt）：验证标定换算 / 圆度 / 对称评分
// 编译: g++ -std=c++11 -O2 -o test_cal tests/test_cal_math_noprobe.cpp -lm
#include <cstdio>
#include <cstring>
#include <cmath>
#include <vector>

static const double PI = 3.14159265358979323846;
struct Pt { double x, y; };

// 仿射拟合: dst = M*src, 正规方程 + 高斯消元
static bool fitAffine(const Pt* s, const Pt* d, int n, double M[2][3]) {
    if (n < 3) return false;
    double A[6][7]; memset(A, 0, sizeof(A));
    for (int i = 0; i < n; ++i) {
        double b1[6] = { s[i].x, s[i].y, 1, 0, 0, 0 };
        double b2[6] = { 0, 0, 0, s[i].x, s[i].y, 1 };
        for (int r = 0; r < 6; ++r) { for (int c = 0; c < 6; ++c) A[r][c] += b1[r]*b1[c]; A[r][6] += b1[r]*d[i].x; }
        for (int r = 0; r < 6; ++r) { for (int c = 0; c < 6; ++c) A[r][c] += b2[r]*b2[c]; A[r][6] += b2[r]*d[i].y; }
    }
    for (int i = 0; i < 6; ++i) {
        int pv = i; double mx = fabs(A[i][i]);
        for (int r = i+1; r < 6; ++r) if (fabs(A[r][i]) > mx) { mx = fabs(A[r][i]); pv = r; }
        if (mx < 1e-12) return false;
        if (pv != i) for (int c = 0; c <= 6; ++c) { double t=A[i][c]; A[i][c]=A[pv][c]; A[pv][c]=t; }
        for (int r = 0; r < 6; ++r) if (r != i) { double f=A[r][i]/A[i][i]; for (int c=0;c<=6;++c) A[r][c]-=f*A[i][c]; }
    }
    M[0][0]=A[0][6]/A[0][0]; M[0][1]=A[1][6]/A[1][1]; M[0][2]=A[2][6]/A[2][2];
    M[1][0]=A[3][6]/A[3][3]; M[1][1]=A[4][6]/A[4][4]; M[1][2]=A[5][6]/A[5][5];
    return true;
}
static Pt applyAffine(const double M[2][3], Pt p) {
    return { M[0][0]*p.x + M[0][1]*p.y + M[0][2], M[1][0]*p.x + M[1][1]*p.y + M[1][2] };
}
static Pt simpleMap(double mmx, double mmy, bool flipY, double rotDeg, Pt off, Pt px) {
    double r = rotDeg*PI/180.0, dx = px.x*mmx, dy = px.y*mmy;
    if (flipY) dy = -dy;
    return { dx*cos(r)-dy*sin(r)+off.x, dx*sin(r)+dy*cos(r)+off.y };
}
static double circularity(const std::vector<Pt>& c) {
    int n=(int)c.size(); if(n<3) return 0; double ar=0, pr=0;
    for(int i=0;i<n;++i){ const Pt&a=c[i]; const Pt&b=c[(i+1)%n]; ar+=(a.x*b.y-b.x*a.y); pr+=hypot(b.x-a.x,b.y-a.y); }
    ar=fabs(ar)/2.0; return pr>1e-9 ? 4.0*PI*ar/(pr*pr) : 0;
}

int main() {
    int fail = 0;
    printf("=== 视觉核心算法自检 (纯C++, 无Qt) ===\n\n");

    // 1. 仿射: 0.05mm/px, Y翻转, 旋转3°, 偏心(10,20)
    double rot=3.0; Pt off={10,20}; int N=9;
    std::vector<Pt> px(N), mc(N);
    for(int i=0;i<N;++i){ px[i]={(i%3)*120.0,(i/3)*120.0}; mc[i]=simpleMap(0.05,0.05,true,rot,off,px[i]); }
    double M[2][3];
    if(!fitAffine(px.data(),mc.data(),N,M)){ printf("[FAIL] 仿射拟合失败\n"); fail++; }
    else {
        double mx=-1e9; for(int i=0;i<N;++i){Pt e=applyAffine(M,px[i]);double d=hypot(e.x-mc[i].x,e.y-mc[i].y); if(d>mx)mx=d;}
        printf("[仿射] 拟合误差=%.4f mm  缩放X=%.5f Y=%.5f mm/px  旋转=%.3f°(期望3.000)  平移=(%.3f,%.3f)(期望10,20)\n",
               mx, hypot(M[0][0],M[1][0]), hypot(M[0][1],M[1][1]), atan2(M[1][0],M[0][0])*180.0/PI, M[0][2], M[1][2]);
        if(mx>0.05){ printf("  [FAIL] 误差过大\n"); fail++; }
        double det=M[0][0]*M[1][1]-M[0][1]*M[1][0], Minv[2][3];
        if(fabs(det)>1e-12){ Minv[0][0]=M[1][1]/det; Minv[0][1]=-M[0][1]/det; Minv[0][2]=(M[0][1]*M[1][2]-M[0][2]*M[1][1])/det;
                             Minv[1][0]=-M[1][0]/det; Minv[1][1]=M[0][0]/det; Minv[1][2]=(M[1][0]*M[0][2]-M[0][0]*M[1][2])/det; }
        Pt b=applyAffine(Minv,mc[4]); printf("[往返] 机械→像素 偏差=%.4f px\n", hypot(b.x-px[4].x,b.y-px[4].y));
        if(hypot(b.x-px[4].x,b.y-px[4].y)>0.5) fail++;
    }

    // 2. 简化模型
    Pt m=simpleMap(0.05,0.05,true,0.0,{100,200},{320,240});
    printf("[简化] 像素(320,240) mm0.05 Y翻转 偏心(100,200) → 机械(%.3f,%.3f)  期望(116.000,188.000)\n", m.x, m.y);
    if(fabs(m.x-116.0)>0.01||fabs(m.y-188.0)>0.01){ printf("  [FAIL]\n"); fail++; }

    // 3. 圆度
    std::vector<Pt> circ, sq;
    for(int i=0;i<36;++i){double a=i*2*PI/36; circ.push_back({cos(a),sin(a)});}
    sq={{0,0},{1,0},{1,1},{0,1}};
    printf("[圆度] 圆=%.3f(应≈1.000)  方=%.3f(应≈0.785)\n", circularity(circ), circularity(sq));
    if(circularity(circ)<0.95||fabs(circularity(sq)-0.7854)>0.02) fail++;

    // 4. 对称性评分
    std::vector<double> rad(36,10.0); double mv=0; for(double r:rad)mv+=r; mv/=rad.size();
    double vv=0; for(double r:rad)vv+=(r-mv)*(r-mv); vv/=rad.size();
    double score=1.0/(1.0+vv/(mv*mv+1e-9));
    printf("[对称] 理想圆 score=%.4f (应≈1.000)\n", score);
    if(score<0.99) fail++;

    printf("\n=== %s ===\n", fail==0 ? "全部通过 ✓" : "存在失败项 ✗\n");
    return fail;
}
