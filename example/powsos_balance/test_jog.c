/* 只在电脑验证命令顺序、时钟回绕和中止保护，无需板卡。 */
#include "jog.h"
#include <assert.h>

/* 无入参。任意一次断言失败即报错，全部通过返回 0。 */
int main(void)
{
    Jog j = {0};
    int16_t level[6] = {0, 0, 16384, 0, 0, 0};
    int16_t tilted[6] = {0, 5604, 15396, 0, 0, 0};
    assert(jog_still(level) && !jog_still(tilted) && !jog_still(0));
    for (int i = 0; i < 6; ++i) {
        int16_t old = level[i];
        level[i] = -32768;
        assert(!jog_still(level));
        level[i] = old;
    }
    jog_command(&j, 'R', 1);
    jog_command(&j, '+', 2);
    level[4] = 394;
    assert(!jog_step(&j, jog_still(level), 3));
    level[4] = 0;
    assert(!jog_step(&j, jog_still(level), 4));
    jog_command(&j, '+', 5);
    assert(!jog_step(&j, 1, 10));
    jog_command(&j, 'L', 20);
    jog_command(&j, '-', 1520);
    assert(!jog_step(&j, 1, 1530));

    jog_command(&j, 'R', UINT32_MAX - 5u);
    jog_command(&j, '+', 2);
    for (unsigned i = 1; i <= 12; ++i) {
        assert(jog_step(&j, 1, 10 * i) == 2 && j.direction == 1);
    }
    assert(!jog_step(&j, 1, 130));
    jog_command(&j, 'L', 200);
    jog_command(&j, '-', 210);
    assert(jog_step(&j, 1, 220) == 1 && j.direction == 0);
    assert(!jog_step(&j, 0, 230));
    assert(!jog_step(&j, 1, 240));

    jog_command(&j, 'L', 300);
    jog_command(&j, '+', 310);
    jog_command(&j, 's', 320);
    assert(!jog_step(&j, 1, 330));
    jog_command(&j, 'L', 400);
    jog_command(&j, '-', 410);
    assert(!jog_step(&j, 1, 570));
    return 0;
}
