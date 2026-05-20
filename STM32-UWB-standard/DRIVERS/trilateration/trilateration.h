/*
 * ============================================================================
 * 文件名：trilateration.h
 * ============================================================================
 * 【文件功能】三边定位算法的头文件，定义坐标向量结构和定位函数接口
 * 【在系统中的角色】
 *   被 dw_main.c 包含，在 UWB 测距完成后调用 GetLocation() 计算标签坐标
 *   核心算法在 trilateration.c 中实现
 * 【核心概念】
 *   三边定位：已知 3~4 个基站的坐标和到各基站的距离，求标签的 (x, y) 坐标
 *   几何意义：每个基站画一个圆（半径=距离），圆的交点就是标签位置
 * ============================================================================
 */
#ifndef __TRILATERATION_H__
#define __TRILATERATION_H__

/* 三边定位使用的球体数量 */
#define TRIL_3SPHERES   3   /* 3 球定位：得到两个交点（二选一） */
#define TRIL_4SPHERES   4   /* 4 球定位：得到唯一解（更精确） */

/*
 * 【结构体】vec3d
 * 【功能】三维向量，用于表示空间中的点或向量
 * 【用途】
 *   - 基站坐标：anchorArray[i] = {x, y, z}，单位：米
 *   - 标签坐标：best_solution = {x, y, z}，单位：米
 *   - 算法中间结果：方向向量、差值向量等
 * 【注意】虽然油罐场景是二维的（z=0），但算法支持三维扩展
 */
typedef struct vec3d vec3d;
struct vec3d {
    double x;
    double y;
    double z;
};

/* ===== 向量运算工具函数 ===== */

/* 向量减法：vector1 - vector2 */
vec3d vdiff(const vec3d vector1, const vec3d vector2);

/* 向量加法：vector1 + vector2 */
vec3d vsum(const vec3d vector1, const vec3d vector2);

/* 向量数乘：vector × n */
vec3d vmul(const vec3d vector, const double n);

/* 向量数除：vector / n */
vec3d vdiv(const vec3d vector, const double n);

/* 两点间欧氏距离：|v1 - v2| */
double vdist(const vec3d v1, const vec3d v2);

/* 向量模长：|vector| = sqrt(x² + y² + z²) */
double vnorm(const vec3d vector);

/* 向量点积：v1 · v2 = x1*x2 + y1*y2 + z1*z2 */
double dot(const vec3d vector1, const vec3d vector2);

/* 向量叉积：v1 × v2（结果垂直于 v1 和 v2 构成的平面） */
vec3d cross(const vec3d vector1, const vec3d vector2);

/*
 * 【函数】GetLocation
 * 【功能】三边定位入口函数，根据基站坐标和距离数组计算标签位置
 * 【参数】
 *   best_solution  - [输出] 计算得到的标签坐标 {x, y, z}
 *   use4thAnchor   - 是否使用第 4 个基站（1=4基站定位更精确，0=3基站定位）
 *   anchorArray    - 4 个基站的坐标数组 {x, y, z}，单位：米
 *   distanceArray  - 到 4 个基站的距离数组，单位：mm（函数内部会转为米）
 * 【返回】
 *   > 0：定位成功，返回 TRIL_3SPHERES(3) 或 TRIL_4SPHERES(4)
 *   < 0：定位失败
 */
int GetLocation(vec3d *best_solution, int use4thAnchor, vec3d *anchorArray, int *distanceArray);

#endif
