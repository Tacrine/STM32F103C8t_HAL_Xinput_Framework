#ifndef __CCMRAM_H__
#define __CCMRAM_H__

/*
 * 定义一个宏 CCMRAM，用于将函数或变量指定到CCM RAM段。
 * 使用此宏的声明将会被编译器放置在CCM（Cacheable Memory）RAM区域中。
 * 这对于需要快速访问且不被系统缓存机制影响的变量或函数非常有用。
 */
#define CCMRAM      __attribute__((section("ccmram")))       /* 代码放入 CCMRAM */
#define CCMRAM_DATA __attribute__((section("ccmram_data")))  /* 数据放入 CCMRAM（独立 section，避免与函数段混用导致 type conflict） */

#endif // __CCMRAM_H__