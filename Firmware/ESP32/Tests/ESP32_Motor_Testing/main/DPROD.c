/* Selected-node production CANopen master probe. Only expedited SDO reads. */
#include <inttypes.h>
#include <stdio.h>

#include "avatar_m_commissioning_profile.h"
#include "can_backend_twai.h"
#include "canopen_master.h"
#include "esp_timer.h"
#include "freertos/FreeRTOS.h"
#include "freertos/task.h"

static uint32_t now_ms(void)
{
    return (uint32_t)(esp_timer_get_time() / 1000);
}

static bool report_upload(CanopenMaster *master, bool started)
{
    while (started && canopen_master_sdo_state(master) == CANOPEN_MASTER_SDO_PENDING) {
        if (!canopen_master_poll_receive_only(master, now_ms())) {
            started = false;
            break;
        }
        vTaskDelay(1);
    }

    const CanopenSdoResponse *response = canopen_master_sdo_response(master);
    const bool ok = started && canopen_master_sdo_state(master) == CANOPEN_MASTER_SDO_COMPLETE &&
                    response != NULL && response->type == CANOPEN_SDO_RESPONSE_READ;
    printf("PROD_SDO,%04X,%u,%u,%08" PRIX32 ",%u,%" PRIu32 ",%d\n",
           (unsigned)master->sdo.index, (unsigned)master->sdo.subindex,
           ok ? (unsigned)response->data_size : 0U, ok ? response->value : 0U,
           (unsigned)canopen_master_sdo_state(master), now_ms() - master->sdo.started_ms, ok);
    canopen_master_sdo_clear(master);
    return ok;
}

void app_main(void)
{
    setvbuf(stdin, NULL, _IONBF, 0);
    /* Beacon periodically to survive a serial port opening after flashing. */
    uint32_t beacon = now_ms() - 1000U;
    unsigned chars = 0;
    int first = 0;
    for (;;) {
        if (now_ms() - beacon >= 1000U) {
            printf("PROD_READY,joint=%u,node=%u\n", (unsigned)TEST_JOINT, (unsigned)TEST_NODE);
            fflush(stdout);
            beacon = now_ms();
        }
        const int c = getchar();
        if (c == EOF) {
            clearerr(stdin);
            vTaskDelay(1);
        } else if (c == '\n' || c == '\r') {
            if (chars != 0)
                break;
        } else {
            if (chars == 0)
                first = c;
            if (chars < 2)
                ++chars;
        }
    }
    if (chars != 1 || first != 'r') {
        printf("PROD_END,CANCELLED\n");
        return;
    }

    CanBackend backend = {0};
    CanopenMaster master;
    can_twai_init(&backend);
    CanopenMasterConfig config = {
        .backend = &backend,
        .node_ids = {TEST_NODE},
        .node_count = 1,
        .sdo_timeout_ms = 200,
    };
    if (!canopen_master_init(&master, &config)) {
        printf("PROD_END,INIT\n");
        can_backend_close(&backend);
        return;
    }

    printf("PROD_BEGIN,joint=%u,node=%u\n", (unsigned)TEST_JOINT, (unsigned)TEST_NODE);
    bool ok = true;
    for (uint8_t sub = 1; ok && sub <= 4; ++sub) {
        ok = report_upload(&master, canopen_master_begin_read_identity(&master, 0, sub, now_ms()));
    }
    for (unsigned check = 0; ok && check < AVATAR_M_STARTUP_CHECK_COUNT; ++check) {
        AvatarMStartupRequirement required;
        if (!avatar_m_startup_requirement(TEST_NODE, check, &required)) {
            ok = false;
            break;
        }
        printf("PROD_EXPECT,%04X,%u,%u,%08" PRIX32 "\n", (unsigned)required.index,
               (unsigned)required.subindex, (unsigned)required.width, required.expected);
        ok = report_upload(&master, canopen_master_begin_read_startup_check(&master, 0, check, now_ms()));
    }
    if (ok)
        ok = report_upload(&master, canopen_master_begin_read_statusword(&master, 0, now_ms()));
    if (ok)
        ok = report_upload(&master, canopen_master_begin_read_actual_position(&master, 0, now_ms()));

    /* Let the live producer arrive, including J2's observed 1000 ms cold default. */
    const uint32_t began = now_ms();
    const AvatarMDrive *drive = canopen_master_drive(&master, 0);
    while (ok && (!drive->heartbeat_seen || drive->heartbeat_raw == 0U) &&
           now_ms() - began < 2500U) {
        ok = canopen_master_poll_receive_only(&master, now_ms());
        vTaskDelay(1);
    }
    printf("PROD_HEARTBEAT,seen=%d,state=%u,controller_tx=%d\n",
           drive->heartbeat_seen, (unsigned)drive->heartbeat_raw, master.controller_heartbeat_sent);
    can_twai_print_status();
    ok = ok && can_twai_diag_clean() && !master.controller_heartbeat_sent;
    canopen_master_close(&master);
    printf("PROD_END,%s\n", ok ? "COMPLETE" : "INCOMPLETE");
    fflush(stdout);
}
