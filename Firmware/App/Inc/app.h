/**
 * @file app.h
 * @brief 应用层启动编排和周期安全任务入口。
 *
 * 本文件使用 UTF-8 中文 Doxygen 注释，描述本模块的接口、数据结构和实现边界。
 */
#ifndef APP_H
#define APP_H

#ifdef __cplusplus
extern "C" {
#endif

/** @brief 初始化所有服务并运行固定周期安全维护循环。 */
void App_Run(void *argument);

#ifdef __cplusplus
}
#endif

#endif /* APP_H */
