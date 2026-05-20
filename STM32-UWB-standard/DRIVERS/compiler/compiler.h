/*
 * ============================================================================
 * 文件名：compiler.h
 * ============================================================================
 * 【文件功能】编译器抽象层，定义跨编译器兼容的类型和宏
 * 【在系统中的角色】被所有文件间接包含，提供基础类型定义
 * 【关键定义】
 *   - TRUE/FALSE：布尔值
 *   - __align4：4 字节对齐属性
 *   - __weak：弱符号属性（可被用户代码覆盖）
 *   - __always_inline：强制内联属性
 * 【版权】Decawave 官方文件
 * ============================================================================
 */

#ifndef COMPILER_H_
#define COMPILER_H_

#ifdef __cplusplus
extern "C" {
#endif


#ifdef __GNUC__
#include <stdint.h>
#include <stdio.h>
#include <stddef.h>
#include <stdlib.h>
#include <string.h>
#include <math.h>
#include <assert.h>
#include <stdbool.h>

#ifndef CLOCKS_PER_SEC
#define CLOCKS_PER_SEC	1000
#endif

#ifndef TRUE
	#define TRUE 		true
#endif
#ifndef FALSE
	#define FALSE		false
#endif

#ifndef __align4
	#define __align4            __attribute__((aligned (4)))
#endif
#ifndef __weak
	#define __weak              __attribute__((weak))
#endif
#ifndef __always_inline
	#define __always_inline     __attribute__((always_inline))
#endif

#endif


#ifdef __cplusplus
}
#endif

#endif /* COMPILER_H_ */
