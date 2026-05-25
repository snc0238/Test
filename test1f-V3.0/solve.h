#ifndef SOLVE_H
#define SOLVE_H

//#define DEBUG_SOLVE

void demo();
// 功能: 声明 solve 接口。
int solve(const char *facelets, char *result);
#ifdef DEBUG_SOLVE
// 功能: 声明 print_table_access 接口。
void print_table_access(void);
#else
#define print_table_access()
#endif
// 功能: 声明 binary_table 接口。
int binary_table(void);

#endif
