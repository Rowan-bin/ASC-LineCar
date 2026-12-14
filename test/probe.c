/* 工具链探针：验证 gcc + C89 风格可用。验证完可以删。 */
#include <stdio.h>

int main(void)
{
    int a[3];
    int s;
    int i;

    a[0] = 1; a[1] = 2; a[2] = 3;
    s = 0;
    for (i = 0; i < 3; i++) {
        s += a[i];
    }
    printf("sum=%d\n", s);
    return 0;
}
