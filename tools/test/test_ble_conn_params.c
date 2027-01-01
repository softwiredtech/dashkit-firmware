// Host test for the connection interval re-ask rule (ble_conn_params.c).
#include <stdio.h>
#include "ble_conn_params.h"

static int failures = 0;
#define CHECK(cond)                                                     \
    do {                                                                \
        if (!(cond)) {                                                  \
            fprintf(stderr, "FAIL %s:%d: %s\n", __FILE__, __LINE__, #cond); \
            failures++;                                                 \
        }                                                               \
    } while (0)

int main(void)
{
    CHECK(!ble_conn_should_reask(12, 0, 100));                      // 15 ms: fine
    CHECK(!ble_conn_should_reask(9, 0, 100));                       // Android HIGH 11.25 ms: fine
    CHECK(!ble_conn_should_reask(24, 0, 4));                        // 30 ms but asked 4 s ago: wait
    CHECK(ble_conn_should_reask(24, 0, 100));                       // 30 ms (iOS's pick from 15-30): ask again
    CHECK(ble_conn_should_reask(80, BLE_REASK_MAX_TRIES - 1, 5));   // 100 ms, last try left
    CHECK(!ble_conn_should_reask(80, BLE_REASK_MAX_TRIES, 59));     // 100 ms, tries used up: slow down
    CHECK(ble_conn_should_reask(80, BLE_REASK_MAX_TRIES, 60));      // ...to one ask a minute
    if (failures) {
        fprintf(stderr, "%d check(s) failed\n", failures);
        return 1;
    }
    printf("ALL TESTS PASSED\n");
    return 0;
}
