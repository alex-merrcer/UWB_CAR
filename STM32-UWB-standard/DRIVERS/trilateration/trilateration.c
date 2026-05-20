/*
 * ============================================================================
 * 文件名：trilateration.c
 * ============================================================================
 * 【文件功能】实现三边定位（Trilateration）算法，从 3~4 个距离值计算标签坐标
 * 【在系统中的角色】
 *   调用者：dw_main.c 中 TWR 测距完成后，调用 GetLocation() 计算标签位置
 *   输入：4 个基站的坐标 + 到各基站的距离（来自 UWB 测距）
 *   输出：标签的 (x, y) 坐标
 * 【核心算法】
 *   1. GetLocation() — 入口函数，处理 3 基站/4 基站的分支逻辑
 *   2. deca_3dlocate() — 尝试多种基站组合，用 GDOP 评估选最优解
 *   3. trilateration() — 核心数学：建立局部坐标系，求球面交点
 *   4. sphereline() — 辅助函数：求线段与球面的交点
 * 【数学原理（白话版）】
 *   已知：基站 A 在 (x1,y1)，距离 r1；基站 B 在 (x2,y2)，距离 r2；...
 *   求：标签位置 (x,y)，使得 (x-x1)²+(y-y1)²=r1²，(x-x2)²+(y-y2)²=r2²，...
 *   方法：建立以 p1 为原点的局部坐标系，用向量投影求解
 *   算法来源：基于 Decawave 官方 RTLS 示例
 * ============================================================================
 */
#include "stdio.h"
#include "math.h"
#include "stdlib.h"
#include "time.h"

#include "trilateration.h"

/*
 * 最大零值阈值：当计算结果的绝对值小于此值时，视为零
 * 用于判断两个点是否"重合"（同心）或向量是否"退化"
 * 0.001 米 = 1 毫米的容差
 */
#define   MAXZERO  0.001

/* 错误码定义 */
#define		ERR_TRIL_CONCENTRIC						-1  /* 两个球同心，无法定位 */
#define		ERR_TRIL_COLINEAR_2SOLUTIONS			-2  /* 三个球共线，有无穷多解 */
#define		ERR_TRIL_SQRTNEGNUMB					-3  /* 开方负数，无实数解 */
#define		ERR_TRIL_NOINTERSECTION_SPHERE4			-4  /* 第4个球与前3个球无交点 */
#define		ERR_TRIL_NEEDMORESPHERE					-5  /* 需要更多球才能定位 */

/*
 * 容错扩展次数：当球面无交点时，逐步扩大半径重试的最大次数
 * 每次重试半径增加 0.1 米（10 厘米），最多扩大 10 次 = 1 米
 * 这是应对 UWB 测距误差的一种容错机制
 */
#define CM_ERR_ADDED (10)

/* Return the difference of two vectors, (vector1 - vector2). */
vec3d vdiff(const vec3d vector1, const vec3d vector2)
{
    vec3d v;
    v.x = vector1.x - vector2.x;
    v.y = vector1.y - vector2.y;
    v.z = vector1.z - vector2.z;
    return v;
}

/* Return the sum of two vectors. */
vec3d vsum(const vec3d vector1, const vec3d vector2)
{
    vec3d v;
    v.x = vector1.x + vector2.x;
    v.y = vector1.y + vector2.y;
    v.z = vector1.z + vector2.z;
    return v;
}

/* Multiply vector by a number. */
vec3d vmul(const vec3d vector, const double n)
{
    vec3d v;
    v.x = vector.x * n;
    v.y = vector.y * n;
    v.z = vector.z * n;
    return v;
}

/* Divide vector by a number. */
vec3d vdiv(const vec3d vector, const double n)
{
    vec3d v;
    v.x = vector.x / n;
    v.y = vector.y / n;
    v.z = vector.z / n;
    return v;
}

/* Return the Euclidean norm. */
double vdist(const vec3d v1, const vec3d v2)
{
    double xd = v1.x - v2.x;
    double yd = v1.y - v2.y;
    double zd = v1.z - v2.z;
    return sqrt(xd * xd + yd * yd + zd * zd);
}

/* Return the Euclidean norm. */
double vnorm(const vec3d vector)
{
    return sqrt(vector.x * vector.x + vector.y * vector.y + vector.z * vector.z);
}

/* Return the dot product of two vectors. */
double dot(const vec3d vector1, const vec3d vector2)
{
    return vector1.x * vector2.x + vector1.y * vector2.y + vector1.z * vector2.z;
}

/* Replace vector with its cross product with another vector. */
vec3d cross(const vec3d vector1, const vec3d vector2)
{
    vec3d v;
    v.x = vector1.y * vector2.z - vector1.z * vector2.y;
    v.y = vector1.z * vector2.x - vector1.x * vector2.z;
    v.z = vector1.x * vector2.y - vector1.y * vector2.x;
    return v;
}

/*
 * 【函数】gdoprate
 * 【功能】计算几何精度因子（GDOP），评估三个基站对标签的几何布局质量
 * 【原理】
 *   GDOP 表示"基站的几何分布对定位精度的影响"
 *   - 三个基站均匀分布在标签周围 → GDOP 小 → 定位精度高
 *   - 三个基站在一条线上 → GDOP 大 → 定位精度低
 * 【参数】
 *   tag - 标签位置（候选解）
 *   p1, p2, p3 - 三个基站的坐标
 * 【返回】0~1 之间的值，越小越好
 * 【用途】在 4 基站定位中，选择 GDOP 最小的组合来获得最精确的结果
 */
double gdoprate(const vec3d tag, const vec3d p1, const vec3d p2, const vec3d p3)
{
    vec3d ex, t1, t2, t3;
    double h, gdop1, gdop2, gdop3, result;

    ex = vdiff(p1, tag);
    h = vnorm(ex);
    t1 = vdiv(ex, h);

    ex = vdiff(p2, tag);
    h = vnorm(ex);
    t2 = vdiv(ex, h);

    ex = vdiff(p3, tag);
    h = vnorm(ex);
    t3 = vdiv(ex, h);

    gdop1 = fabs(dot(t1, t2));
    gdop2 = fabs(dot(t2, t3));
    gdop3 = fabs(dot(t3, t1));

    if (gdop1 < gdop2) result = gdop2; else result = gdop1;
    if (result < gdop3) result = gdop3;

    return result;
}

/*
 * 【函数】sphereline
 * 【功能】求线段 p1-p2 与球心 sc、半径 r 的球面的交点
 * 【数学原理】
 *   线段参数方程：P = p1 + mu × (p2 - p1)，mu ∈ [0,1]
 *   球面方程：|P - sc|² = r²
 *   联立得一元二次方程：a×mu² + b×mu + c = 0
 *   解出 mu1, mu2 即为两个交点的参数值
 * 【参数】
 *   p1, p2 - 线段两端点
 *   sc     - 球心坐标
 *   r      - 球半径
 *   mu1, mu2 - [输出] 交点参数（0~1 表示在线段上）
 * 【返回】0 成功，-1 无交点
 */
int sphereline(const vec3d p1, const vec3d p2, const vec3d sc, double r, double *const mu1, double *const mu2)
{
   double a,b,c;
   double bb4ac;
   vec3d dp;

   dp.x = p2.x - p1.x;
   dp.y = p2.y - p1.y;
   dp.z = p2.z - p1.z;

   a = dp.x * dp.x + dp.y * dp.y + dp.z * dp.z;

   b = 2 * (dp.x * (p1.x - sc.x) + dp.y * (p1.y - sc.y) + dp.z * (p1.z - sc.z));

   c = sc.x * sc.x + sc.y * sc.y + sc.z * sc.z;
   c += p1.x * p1.x + p1.y * p1.y + p1.z * p1.z;
   c -= 2 * (sc.x * p1.x + sc.y * p1.y + sc.z * p1.z);
   c -= r * r;

   bb4ac = b * b - 4 * a * c;

   if (fabs(a) == 0 || bb4ac < 0) {
      *mu1 = 0;
      *mu2 = 0;
      return -1;
   }

   *mu1 = (-b + sqrt(bb4ac)) / (2 * a);
   *mu2 = (-b - sqrt(bb4ac)) / (2 * a);

   return 0;
}

/*
 * 【函数】trilateration — 三边定位核心算法
 * 【功能】给定 4 个球心坐标和半径，求球面交点（标签位置）
 * 【算法步骤】
 *   阶段 1：用前 3 个球求两个候选解 result1, result2
 *     1. 以 p1 为原点，建立局部坐标系（ex, ey, ez）
 *        - ex = (p3-p1)/|p3-p1|，指向 p3 的单位向量
 *        - ey = 垂直于 ex 的单位向量（在 p1-p2-p3 平面内）
 *        - ez = ex × ey，法向量
 *     2. 将三个球的交点问题转化为求 (x, y, z) 的方程
 *        - x = (r1²-r2²)/(2h) + h/2
 *        - y = (r1²-r3²+i²)/(2j) + j/2 - x*i/j
 *        - z = ±sqrt(r1²-x²-y²)
 *     3. 转回世界坐标：result = p1 + x*ex + y*ey + z*ez
 *     4. z 的正负给出两个解（球面交于一个圆，与平面交于两点）
 *
 *   阶段 2：用第 4 个球从两个候选解中选出最佳解
 *     1. 检查第 4 个球是否与前 3 个球同心（如果是则无法区分）
 *     2. 计算 result1 和 result2 到 p4 的距离
 *     3. 选距离更接近 r4 的那个作为 best_solution
 *     4. 如果 result1-result2 连线与球 4 有交点，用交点修正
 *
 * 【返回】TRIL_3SPHERES(3) 或 TRIL_4SPHERES(4)，负数表示错误
 */
int trilateration(vec3d *const result1,
                  vec3d *const result2,
                  vec3d *const best_solution,
                  const vec3d p1, const double r1,
                  const vec3d p2, const double r2,
                  const vec3d p3, const double r3,
                  const vec3d p4, const double r4,
                  const double maxzero)
{
    vec3d	ex, ey, ez, t1, t2, t3;
    double	h, i, j, x, y, z, t;
    double	mu1, mu2, mu;
    int result;

    /*
     * ===== 阶段 1：用前 3 个球求两个候选解 =====
     * 算法思路：
     *   1. 先检查任意两个球是否"同心"（球心重合），同心则无法定位
     *   2. 以 p1 为原点建立局部坐标系，简化计算
     *   3. 在局部坐标系中解方程，得到两个交点
     *   4. 转回世界坐标
     */

    /* 第一步：检查 p1、p2、p3 是否有同心的情况 */
    // 如果有两个球同心，它们的球面要么重合要么不相交，无法定位

    /* h = |p3 - p1|, ex = (p3 - p1) / |p3 - p1| */
    ex = vdiff(p3, p1); // vector p13
    h = vnorm(ex); // scalar p13
    if (h <= maxzero) {
        /* p1 and p3 are concentric, not good to obtain a precise intersection point */
        //printf("concentric13 return -1\n");
        return ERR_TRIL_CONCENTRIC;
    }

    /* h = |p3 - p2|, ex = (p3 - p2) / |p3 - p2| */
    ex = vdiff(p3, p2); // vector p23
    h = vnorm(ex); // scalar p23
    if (h <= maxzero) {
        /* p2 and p3 are concentric, not good to obtain a precise intersection point */
        //printf("concentric23 return -1\n");
        return ERR_TRIL_CONCENTRIC;
    }

    /* h = |p2 - p1|, ex = (p2 - p1) / |p2 - p1| */
    ex = vdiff(p2, p1); // vector p12
    h = vnorm(ex); // scalar p12
    if (h <= maxzero) {
        /* p1 and p2 are concentric, not good to obtain a precise intersection point */
        //printf("concentric12 return -1\n");
        return ERR_TRIL_CONCENTRIC;
    }
    ex = vdiv(ex, h); // ex = (p2-p1)/|p2-p1|，局部坐标系的 x 轴单位向量

    /* t1 = p3 - p1, t2 = ex (ex . (p3 - p1)) */
    t1 = vdiff(p3, p1); // vector p13
    i = dot(ex, t1); // the scalar of t1 on the ex direction
    t2 = vmul(ex, i); // colinear vector to p13 with the length of i

    /* ey = (t1 - t2), t = |t1 - t2| */
    ey = vdiff(t1, t2); // vector t21 perpendicular to t1
    t = vnorm(ey); // scalar t21
    if (t > maxzero) {
        /* ey = (t1 - t2) / |t1 - t2| */
        ey = vdiv(ey, t); // unit vector ey with respect to p1 (new coordinate system)

        /* j = ey . (p3 - p1) */
        j = dot(ey, t1); // scalar t1 on the ey direction
    } else
        j = 0.0;

    /* Note: t <= maxzero implies j = 0.0. */
    if (fabs(j) <= maxzero) {

        /* Is point p1 + (r1 along the axis) the intersection? */
        t2 = vsum(p1, vmul(ex, r1));
        if (fabs(vnorm(vdiff(p2, t2)) - r2) <= maxzero &&
            fabs(vnorm(vdiff(p3, t2)) - r3) <= maxzero) {
            /* Yes, t2 is the only intersection point. */
            if (result1)
                *result1 = t2;
            if (result2)
                *result2 = t2;
            return TRIL_3SPHERES;
        }

        /* Is point p1 - (r1 along the axis) the intersection? */
        t2 = vsum(p1, vmul(ex, -r1));
        if (fabs(vnorm(vdiff(p2, t2)) - r2) <= maxzero &&
            fabs(vnorm(vdiff(p3, t2)) - r3) <= maxzero) {
            /* Yes, t2 is the only intersection point. */
            if (result1)
                *result1 = t2;
            if (result2)
                *result2 = t2;
            return TRIL_3SPHERES;
        }
        /* p1, p2 and p3 are colinear with more than one solution */
        return ERR_TRIL_COLINEAR_2SOLUTIONS;
    }

    /* ez = ex x ey — 局部坐标系的 z 轴（垂直于 p1-p2-p3 平面） */
    ez = cross(ex, ey);

    /*
     * 核心公式：在局部坐标系中求交点
     * x = (r1²-r2²)/(2h) + h/2
     *   来源：|P-p1|²=r1² 和 |P-p2|²=r2² 联立消去 y,z 项
     * y = (r1²-r3²+i²)/(2j) + j/2 - x*i/j
     *   来源：|P-p1|²=r1² 和 |P-p3|²=r3² 联立消去 z 项
     * z = ±sqrt(r1²-x²-y²)
     *   来源：代入 |P-p1|²=r1² 求 z，正负各一个解
     */
    x = (r1*r1 - r2*r2) / (2*h) + h / 2;
    y = (r1*r1 - r3*r3 + i*i) / (2*j) + j / 2 - x * i / j;
    z = r1*r1 - x*x - y*y;
    if (z < -maxzero) {
        /* The solution is invalid, square root of negative number */
        return ERR_TRIL_SQRTNEGNUMB;
    } else
    if (z > 0.0)
        z = sqrt(z);
    else
        z = 0.0;

    /* t2 = p1 + x ex + y ey */
    t2 = vsum(p1, vmul(ex, x));
    t2 = vsum(t2, vmul(ey, y));

    /* result1 = p1 + x ex + y ey + z ez */
    if (result1)
        *result1 = vsum(t2, vmul(ez, z));

    /* result1 = p1 + x ex + y ey - z ez */
    if (result2)
        *result2 = vsum(t2, vmul(ez, -z));

    /* ===== 阶段 1 结束：得到两个候选解 result1 和 result2 ===== */

    /*
     * ===== 阶段 2：用第 4 个球从两个候选解中选出最佳解 =====
     * 原理：3 个球面交于一个圆，两个候选解分别在圆的两侧
     *       第 4 个球的作用是"打破对称性"，选离第 4 个球更近的那个
     * 步骤：
     *   1. 检查第 4 个球是否与前 3 个球同心（同心则跳过）
     *   2. 计算 result1 和 result2 到 p4 的距离
     *   3. 选距离更接近 r4 的作为 best_solution
     */

    /* 检查第 4 个球是否与前 3 个球同心 */

    /* h = |p4 - p1|, ex = (p4 - p1) / |p4 - p1| */
    ex = vdiff(p4, p1); // vector p14
    h = vnorm(ex); // scalar p14
    if (h <= maxzero) {
        /* p1 and p4 are concentric, not good to obtain a precise intersection point */
        //printf("concentric14 return 0\n");
        return TRIL_3SPHERES;
    }
    /* h = |p4 - p2|, ex = (p4 - p2) / |p4 - p2| */
    ex = vdiff(p4, p2); // vector p24
    h = vnorm(ex); // scalar p24
    if (h <= maxzero) {
        /* p2 and p4 are concentric, not good to obtain a precise intersection point */
        //printf("concentric24 return 0\n");
        return TRIL_3SPHERES;
    }
    /* h = |p4 - p3|, ex = (p4 - p3) / |p4 - p3| */
    ex = vdiff(p4, p3); // vector p34
    h = vnorm(ex); // scalar p34
    if (h <= maxzero) {
        /* p3 and p4 are concentric, not good to obtain a precise intersection point */
        //printf("concentric34 return 0\n");
        return TRIL_3SPHERES;
    }

    // if sphere 4 is not concentric to any sphere, then best solution can be obtained
    /* find i as the distance of result1 to p4 */
    t3 = vdiff(*result1, p4);
    i = vnorm(t3);
    /* find h as the distance of result2 to p4 */
    t3 = vdiff(*result2, p4);
    h = vnorm(t3);

    /* pick the result1 as the nearest point to the center of sphere 4 */
    if (i > h) {
        *best_solution = *result1;
        *result1 = *result2;
        *result2 = *best_solution;
    }

    int count4 = 0;
    double rr4 = r4;
    result = 1;
    /* intersect result1-result2 vector with sphere 4 */
    while(result && count4 < 10)
    {
        result=sphereline(*result1, *result2, p4, rr4, &mu1, &mu2);
        rr4+=0.1;
        count4++;
    }

    if (result) {

        /* No intersection between sphere 4 and the line with the gradient of result1-result2! */
        *best_solution = *result1; // result1 is the closer solution to sphere 4
        //return ERR_TRIL_NOINTERSECTION_SPHERE4;

    } else {

        if (mu1 < 0 && mu2 < 0) {

            /* if both mu1 and mu2 are less than 0 */
            /* result1-result2 line segment is outside sphere 4 with no intersection */
            if (fabs(mu1) <= fabs(mu2)) mu = mu1; else mu = mu2;
            /* h = |result2 - result1|, ex = (result2 - result1) / |result2 - result1| */
            ex = vdiff(*result2, *result1); // vector result1-result2
            h = vnorm(ex); // scalar result1-result2
            ex = vdiv(ex, h); // unit vector ex with respect to result1 (new coordinate system)
            /* 50-50 error correction for mu */
            mu = 0.5*mu;
            /* t2 points to the intersection */
            t2 = vmul(ex, mu*h);
            t2 = vsum(*result1, t2);
            /* the best solution = t2 */
            *best_solution = t2;

        } else if ((mu1 < 0 && mu2 > 1) || (mu2 < 0 && mu1 > 1)) {

            /* if mu1 is less than zero and mu2 is greater than 1, or the other way around */
            /* result1-result2 line segment is inside sphere 4 with no intersection */
            if (mu1 > mu2) mu = mu1; else mu = mu2;
            /* h = |result2 - result1|, ex = (result2 - result1) / |result2 - result1| */
            ex = vdiff(*result2, *result1); // vector result1-result2
            h = vnorm(ex); // scalar result1-result2
            ex = vdiv(ex, h); // unit vector ex with respect to result1 (new coordinate system)
            /* t2 points to the intersection */
            t2 = vmul(ex, mu*h);
            t2 = vsum(*result1, t2);
            /* vector t2-result2 with 50-50 error correction on the length of t3 */
            t3 = vmul(vdiff(*result2, t2),0.5);
            /* the best solution = t2 + t3 */
            *best_solution = vsum(t2, t3);

        } else if (((mu1 > 0 && mu1 < 1) && (mu2 < 0 || mu2 > 1))
                || ((mu2 > 0 && mu2 < 1) && (mu1 < 0 || mu1 > 1))) {

            /* if one mu is between 0 to 1 and the other is not */
            /* result1-result2 line segment intersects sphere 4 at one point */
            if (mu1 >= 0 && mu1 <= 1) mu = mu1; else mu = mu2;
            /* add or subtract with 0.5*mu to distribute error equally onto every sphere */
            if (mu <= 0.5) mu-=0.5*mu; else mu-=0.5*(1-mu);
            /* h = |result2 - result1|, ex = (result2 - result1) / |result2 - result1| */
            ex = vdiff(*result2, *result1); // vector result1-result2
            h = vnorm(ex); // scalar result1-result2
            ex = vdiv(ex, h); // unit vector ex with respect to result1 (new coordinate system)
            /* t2 points to the intersection */
            t2 = vmul(ex, mu*h);
            t2 = vsum(*result1, t2);
            /* the best solution = t2 */
            *best_solution = t2;

        } else if (mu1 == mu2) {

            /* if both mu1 and mu2 are between 0 and 1, and mu1 = mu2 */
            /* result1-result2 line segment is tangential to sphere 4 at one point */
            mu = mu1;
            /* add or subtract with 0.5*mu to distribute error equally onto every sphere */
            if (mu <= 0.25) mu-=0.5*mu;
            else if (mu <=0.5) mu-=0.5*(0.5-mu);
            else if (mu <=0.75) mu-=0.5*(mu-0.5);
            else mu-=0.5*(1-mu);
            /* h = |result2 - result1|, ex = (result2 - result1) / |result2 - result1| */
            ex = vdiff(*result2, *result1); // vector result1-result2
            h = vnorm(ex); // scalar result1-result2
            ex = vdiv(ex, h); // unit vector ex with respect to result1 (new coordinate system)
            /* t2 points to the intersection */
            t2 = vmul(ex, mu*h);
            t2 = vsum(*result1, t2);
            /* the best solution = t2 */
            *best_solution = t2;

        } else {

            /* if both mu1 and mu2 are between 0 and 1 */
            /* result1-result2 line segment intersects sphere 4 at two points */

            //return ERR_TRIL_NEEDMORESPHERE;

            mu = mu1 + mu2;
            /* h = |result2 - result1|, ex = (result2 - result1) / |result2 - result1| */
            ex = vdiff(*result2, *result1); // vector result1-result2
            h = vnorm(ex); // scalar result1-result2
            ex = vdiv(ex, h); // unit vector ex with respect to result1 (new coordinate system)
            /* 50-50 error correction for mu */
            mu = 0.5*mu;
            /* t2 points to the intersection */
            t2 = vmul(ex, mu*h);
            t2 = vsum(*result1, t2);
            /* the best solution = t2 */
            *best_solution = t2;

        }

    }

    return TRIL_4SPHERES;

    /******** END OF FINDING ONE SOLUTION BY INTRODUCING ONE MORE SPHERE *********/
}


/*
 * 【函数】deca_3dlocate
 * 【功能】封装 trilateration()，增加容错和组合优化
 * 【策略】
 *   1. 尝试不同顺序的 4 球组合（轮流把每个球放最后）
 *   2. 每次尝试中，如果球面无交点，逐步扩大半径重试（最多 10 次，每次 +0.1m）
 *   3. 用 GDOP 评估每种组合的精度，选最优的
 * 【为什么需要这个函数？】
 *   - UWB 测距有误差，可能导致球面不严格相交
 *   - 扩大半径是一种容错机制，让算法在有噪声时仍能工作
 *   - 不同的球顺序可能给出不同精度的解，GDOP 帮我们选最好的
 */
int deca_3dlocate (	vec3d	*const solution1,
                    vec3d	*const solution2,
                    vec3d	*const best_solution,
                    int		*const nosolution_count,
                    double	*const best_3derror,
                    double	*const best_gdoprate,
                    vec3d p1, double r1,
                    vec3d p2, double r2,
                    vec3d p3, double r3,
                    vec3d p4, double r4,
                    int *combination)
{
    vec3d	o1, o2, solution, ptemp;
    double	/*error_3dcompare1, error_3dcompare2,*/ rtemp;
    double	gdoprate_compare1, gdoprate_compare2;
    double	ovr_r1, ovr_r2, ovr_r3, ovr_r4;
    int		overlook_count, combination_counter;
    int		trilateration_errcounter, trilateration_mode34;
    int		success, concentric, result;

    trilateration_errcounter = 0;
    trilateration_mode34 = 0;

    combination_counter = 1; /* four spheres combination */

    *best_gdoprate = 1; /* put the worst gdoprate init */
    gdoprate_compare1 = 1; gdoprate_compare2 = 1;
    //error_3dcompare1 = 0;

    do {
        success = 0;
        concentric = 0;
        overlook_count = 0;
        ovr_r1 = r1; ovr_r2 = r2; ovr_r3 = r3; ovr_r4 = r4;

        do {

            result = trilateration(&o1, &o2, &solution, p1, ovr_r1, p2, ovr_r2, p3, ovr_r3, p4, ovr_r4, MAXZERO);

            switch (result)
            {
                case TRIL_3SPHERES: // 3 spheres are used to get the result
                    trilateration_mode34 = TRIL_3SPHERES;
                    success = 1;
                    break;

                case TRIL_4SPHERES: // 4 spheres are used to get the result
                    trilateration_mode34 = TRIL_4SPHERES;
                    success = 1;
                    break;

                case ERR_TRIL_CONCENTRIC:
                    concentric = 1;
                    break;

                default: // any other return value goes here
                    ovr_r1 += 0.10;
                    ovr_r2 += 0.10;
                    ovr_r3 += 0.10;
                    ovr_r4 += 0.10;
                    overlook_count++;
                    break;
            }


        } while (!success && (overlook_count <= CM_ERR_ADDED) && !concentric);

        if (success)
        {
            switch (result)
            {
            case TRIL_3SPHERES:
                *solution1 = o1;
                *solution2 = o2;
                *nosolution_count = overlook_count;

                combination_counter = 0;
                break;

            case TRIL_4SPHERES:

                /* calculate the new gdop */
                gdoprate_compare1	= gdoprate(solution, p1, p2, p3);

                /* compare and swap with the better result */
                if (gdoprate_compare1 <= gdoprate_compare2)
                {

                    *solution1 = o1;
                    *solution2 = o2;
                    *best_solution	= solution;
                    *nosolution_count = overlook_count;
                    *best_3derror	= sqrt((vnorm(vdiff(solution, p1))-r1)*(vnorm(vdiff(solution, p1))-r1) +
                                        (vnorm(vdiff(solution, p2))-r2)*(vnorm(vdiff(solution, p2))-r2) +
                                        (vnorm(vdiff(solution, p3))-r3)*(vnorm(vdiff(solution, p3))-r3) +
                                        (vnorm(vdiff(solution, p4))-r4)*(vnorm(vdiff(solution, p4))-r4));
                    *best_gdoprate	= gdoprate_compare1;

                    /* save the previous result */
                    //error_3dcompare2 = error_3dcompare1;
                    gdoprate_compare2 = gdoprate_compare1;

                    *combination = 5 - combination_counter;

//                    ptemp = p1; p1 = p2; p2 = p3; p3 = p4; p4 = ptemp;
//                    rtemp = r1; r1 = r2; r2 = r3; r3 = r4; r4 = rtemp;
//                    combination_counter--;

                }

                ptemp = p1; p1 = p2; p2 = p3; p3 = p4; p4 = ptemp;
                rtemp = r1; r1 = r2; r2 = r3; r3 = r4; r4 = rtemp;
                combination_counter--;
                if(combination_counter<0)
                {
                    combination_counter=0;
                }
                break;

            default:
                break;
            }
        }
        else
        {
            trilateration_errcounter++;
            //trilateration_errcounter = 4;
            //combination_counter = 0;
            combination_counter--;
            if(combination_counter<0)
            {
               combination_counter=0;
            }
        }


    } while (combination_counter);

    // if it gives error for all 4 sphere combinations then no valid result is given
    // otherwise return the trilateration mode used
    if (trilateration_errcounter >= 4)
        return -1;
    else
        return trilateration_mode34;

}


/*
 * 【函数】GetLocation — 三边定位入口函数
 * 【功能】根据 4 个基站坐标和到各基站的距离，计算标签的 (x, y, z) 坐标
 * 【参数】
 *   best_solution  - [输出] 最终的标签坐标
 *   use4thAnchor   - 1=使用 4 个基站（更精确），0=仅用 3 个基站
 *   anchorArray    - 4 个基站的坐标 {x, y, z}，单位：米
 *   distanceArray  - 到 4 个基站的距离，单位：mm，-1 表示该基站无效
 * 【逻辑】
 *   - 4 基站模式：直接用 4 个球定位
 *   - 3 基站模式：根据哪个基站无效，选择剩余 3 个球定位
 *     例如 distanceArray[3]<0 表示 A3 无效，用 A0/A1/A2 定位
 * 【返回】TRIL_3SPHERES(3) 或 TRIL_4SPHERES(4)，-1 表示失败
 */
int GetLocation(vec3d *best_solution, int use4thAnchor, vec3d* anchorArray, int *distanceArray)
{

    vec3d	o1, o2, p1, p2, p3, p4;
    double	r1 = 0, r2 = 0, r3 = 0, r4 = 0, best_3derror, best_gdoprate;
    int		result;
    int     error, combination;

    if (use4thAnchor == 0)//3基站定位
    {
        if(distanceArray[3]<0)//A3无效 A0 A1 A2有效，执行3基站定位
        {
            /* Anchors coordinate */
            p1.x = anchorArray[0].x;		p1.y = anchorArray[0].y;	p1.z = anchorArray[0].z;
            p2.x = anchorArray[1].x;		p2.y = anchorArray[1].y;	p2.z = anchorArray[1].z;
            p3.x = anchorArray[2].x;		p3.y = anchorArray[2].y;	p3.z = anchorArray[2].z;
            p4.x = p1.x;		            p4.y = p1.y;	            p4.z = p1.z;

            r1 = (double) distanceArray[0] / 1000.0;
            r2 = (double) distanceArray[1] / 1000.0;
            r3 = (double) distanceArray[2] / 1000.0;
            r4 = r1;
        }
        else if(distanceArray[0]<0)//A0无效 A1 A2 A3有效，执行3基站定位
        {
            /* Anchors coordinate */
            p1.x = anchorArray[1].x;		p1.y = anchorArray[1].y;	p1.z = anchorArray[1].z;
            p2.x = anchorArray[2].x;		p2.y = anchorArray[2].y;	p2.z = anchorArray[2].z;
            p3.x = anchorArray[3].x;		p3.y = anchorArray[3].y;	p3.z = anchorArray[3].z;
            p4.x = p1.x;		            p4.y = p1.y;	            p4.z = p1.z;

            r1 = (double) distanceArray[1] / 1000.0;
            r2 = (double) distanceArray[2] / 1000.0;
            r3 = (double) distanceArray[3] / 1000.0;
            r4 = r1;
        }
        else if(distanceArray[1]<0)//A1无效 A0 A2 A3有效，执行3基站定位
        {
            /* Anchors coordinate */
            p1.x = anchorArray[0].x;		p1.y = anchorArray[0].y;	p1.z = anchorArray[0].z;
            p2.x = anchorArray[2].x;		p2.y = anchorArray[2].y;	p2.z = anchorArray[2].z;
            p3.x = anchorArray[3].x;		p3.y = anchorArray[3].y;	p3.z = anchorArray[3].z;
            p4.x = p1.x;		            p4.y = p1.y;	            p4.z = p1.z;

            r1 = (double) distanceArray[0] / 1000.0;
            r2 = (double) distanceArray[2] / 1000.0;
            r3 = (double) distanceArray[3] / 1000.0;
            r4 = r1;
        }
        else if(distanceArray[2]<0)//A2无效 A0 A1 A3有效，执行3基站定位
        {
            /* Anchors coordinate */
            p1.x = anchorArray[0].x;		p1.y = anchorArray[0].y;	p1.z = anchorArray[0].z;
            p2.x = anchorArray[1].x;		p2.y = anchorArray[1].y;	p2.z = anchorArray[1].z;
            p3.x = anchorArray[3].x;		p3.y = anchorArray[3].y;	p3.z = anchorArray[3].z;
            p4.x = p1.x;		            p4.y = p1.y;	            p4.z = p1.z;

            r1 = (double) distanceArray[0] / 1000.0;
            r2 = (double) distanceArray[1] / 1000.0;
            r3 = (double) distanceArray[3] / 1000.0;
            r4 = r1;
        }
    }
    else//4基站定位
    {
        /* Anchors coordinate */
        p1.x = anchorArray[0].x;		p1.y = anchorArray[0].y;	p1.z = anchorArray[0].z;
        p2.x = anchorArray[1].x;		p2.y = anchorArray[1].y;	p2.z = anchorArray[1].z;
        p3.x = anchorArray[2].x;		p3.y = anchorArray[2].y;	p3.z = anchorArray[2].z;
        p4.x = anchorArray[3].x;		p4.y = anchorArray[3].y;	p4.z = anchorArray[3].z;

        r1 = (double) distanceArray[0] / 1000.0;
        r2 = (double) distanceArray[1] / 1000.0;
        r3 = (double) distanceArray[2] / 1000.0;
        r4 = (double) distanceArray[3] / 1000.0;

    }
    
    result = deca_3dlocate (&o1, &o2, best_solution, &error, &best_3derror, &best_gdoprate,
                            p1, r1, p2, r2, p3, r3, p4, r4, &combination);

    if (result >= 0)
    {
        if(o1.z <= o2.z) best_solution->z = o1.z; else best_solution->z = o2.z;
        if (use4thAnchor == 0 || result == TRIL_3SPHERES)
        {
            if(o1.z < p1.z) *best_solution = o1; else *best_solution = o2; //assume tag is below the anchors (1, 2, and 3)
        }

        return result;

    }

    return -1;
}

