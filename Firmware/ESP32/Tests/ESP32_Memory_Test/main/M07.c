
#include <stdio.h>
#include <stdint.h>
#include <string.h>

#include "esp32_spi_bus.h"
#include "qspi_nor_validated_storage.h"
#include "w25_artifact_crc.h"

#include "freertos/FreeRTOS.h"
#include "freertos/task.h"

#define STORAGE_BASE     0x010000U
#define STORAGE_CAPACITY 1024U
#define SAMPLE_COUNT     513U
#define READ_BATCH       32U

#define ORIGINAL_SEED     10000U
#define CANDIDATE_SEED    20000U
#define INTERRUPTED_SEED  30000U

#define ORIGINAL_CRC      0xB107F06EU
#define ORIGINAL_ARTIFACT 0x0C2B19C9U

static W25Q512JVBus bus;
static W25Q512JV raw_flash;

static QspiNorValidatedStorage writer;
static QspiNorValidatedStorage reader;

static PathValidationStorage storage;
static ValidatedTrajectory metadata;

static PvExecutionSample batch[READ_BATCH];

static bool automated_passed = false;

static PvExecutionSample make_sample(
    uint32_t index, uint32_t seed)
{
    PvExecutionSample sample = {0};

    for (unsigned j = 0; j < PATH_VALIDATION_DOF; j++)
    {
        int32_t magnitude =
            (int32_t)(seed + index * 100U + j * 10U);

        sample.target_position_units[j] =
            (j % 2U == 0U) ? magnitude : -magnitude;
    }

    return sample;
}

static bool report(const char *name, bool passed)
{
    printf("%s: %s\n", name,
           passed ? "PASS" : "FAIL");

    return passed;
}

static bool verify_samples(
    QspiNorValidatedStorage *s,
    uint32_t seed)
{
    unsigned correct = 0;

    for (uint32_t first = 0;
         first < SAMPLE_COUNT;
         first += READ_BATCH)
    {
        uint32_t remaining = SAMPLE_COUNT - first;

        uint32_t count =
            remaining < READ_BATCH ? remaining : READ_BATCH;

        if (!qspi_nor_validated_storage_read_samples(
                first, batch, count, s))
        {
            return false;
        }

        for (uint32_t k = 0; k < count; k++)
        {
            PvExecutionSample expected =
                make_sample(first + k, seed);

            if (memcmp(&expected, &batch[k],
                       sizeof(expected)) != 0)
            {
                return false;
            }

            correct++;
        }
    }

    printf("Samples verified: %u/%u\n",
           correct, SAMPLE_COUNT);

    return correct == SAMPLE_COUNT;
}

static bool load_reader(void)
{
    return
        qspi_nor_validated_storage_init(
            &reader, STORAGE_BASE, STORAGE_CAPACITY) &&
        qspi_nor_validated_storage_load_committed(&reader);
}

static bool verify_original(void)
{
    if (!load_reader())
        return false;

    printf("Recovered slot: %d\n", reader.active_slot);

    printf("Recovered program ID: %lu\n",
           (unsigned long)reader.metadata.program_id);

    printf("Recovered payload CRC: 0x%08lX\n",
           (unsigned long)reader.metadata.sample_data_crc);

    printf("Recovered artifact CRC: 0x%08lX\n",
           (unsigned long)reader.metadata.artifact_crc);

    if (reader.active_slot != 0 ||
        !reader.committed ||
        !reader.readback_verified ||
        reader.scan_io_error_mask != 0 ||
        reader.metadata.program_id != 74U ||
        reader.metadata.sample_count != SAMPLE_COUNT ||
        reader.metadata.sample_data_crc != ORIGINAL_CRC ||
        reader.metadata.artifact_crc != ORIGINAL_ARTIFACT)
    {
        return false;
    }

    return verify_samples(&reader, ORIGINAL_SEED);
}

static bool prepare_candidate(
    uint32_t seed, uint32_t program_id)
{
    /* Never start an update unless Slot A is valid. */

    if (!verify_original())
        return false;

    if (!qspi_nor_validated_storage_init(
            &writer, STORAGE_BASE, STORAGE_CAPACITY))
    {
        return false;
    }

    memset(&storage, 0, sizeof(storage));

    qspi_nor_validated_storage_bind(&writer, &storage);

    if (!storage.begin(storage.context))
        return false;

    if (writer.write_slot != 1)
    {
        storage.abort(storage.context);
        return false;
    }

    printf("Writing candidate to Slot B\n");

    uint32_t crc = UINT32_C(0xFFFFFFFF);

    for (uint32_t i = 0; i < SAMPLE_COUNT; i++)
    {
        PvExecutionSample sample = make_sample(i, seed);

        crc = w25q512jv_crc32(
            crc, &sample, sizeof(sample));

        if (!storage.write_sample(
                i, &sample, storage.context))
        {
            storage.abort(storage.context);
            return false;
        }
    }

    memset(&metadata, 0, sizeof(metadata));

    metadata.program_id = program_id;
    metadata.source_revision = 10U;
    metadata.source_crc = 0x87654321U;

    metadata.sample_data_crc = ~crc;
    metadata.sample_count = SAMPLE_COUNT;
    metadata.segment_count = 1U;

    metadata.sample_period_us =
        PATH_VALIDATION_SAMPLE_PERIOD_US;

    metadata.duration_s =
        SAMPLE_COUNT * PATH_VALIDATION_SAMPLE_PERIOD_S;

    metadata.path_length_m = 0.25;

    metadata.segments[0].first_sample = 0U;
    metadata.segments[0].sample_count = SAMPLE_COUNT;
    metadata.segments[0].segment_type = TEACH_SEGMENT_LINE;

    metadata.artifact_crc = w25_artifact_crc(&metadata);

    return true;
}

static bool run_automated_tests(void)
{
    printf("\n--- M07-A: Incorrect payload CRC ---\n");

    if (!prepare_candidate(CANDIDATE_SEED, 75U))
        return false;

    ValidatedTrajectory bad = metadata;

    bad.sample_data_crc ^= 1U;
    bad.artifact_crc = w25_artifact_crc(&bad);

    bool rejected =
        !storage.commit(&bad, storage.context);

    if (!report("Incorrect payload CRC rejected", rejected))
        return false;

    printf("\n--- M07-B: Incorrect artifact CRC ---\n");

    bad = metadata;
    bad.artifact_crc ^= 1U;

    rejected =
        !storage.commit(&bad, storage.context);

    if (!report("Incorrect artifact CRC rejected", rejected))
        return false;

    printf("\n--- M07-C: Abort recovery ---\n");

    storage.abort(storage.context);

    if (!report("Original trajectory preserved",
                verify_original()))
    {
        return false;
    }

    printf("\n--- M07-D: Committed data corruption ---\n");

    if (!prepare_candidate(CANDIDATE_SEED, 75U))
        return false;

    if (!storage.commit(&metadata, storage.context))
    {
        storage.abort(storage.context);
        return false;
    }

    printf("Candidate commit: PASS\n");

    if (!load_reader() ||
        reader.active_slot != 1 ||
        reader.metadata.program_id != 75U ||
        reader.metadata.sample_data_crc !=
            metadata.sample_data_crc ||
        !verify_samples(&reader, CANDIDATE_SEED))
    {
        return false;
    }

    printf("New trajectory selected: PASS\n");

    /* Fault injection:
       Modify one payload byte in Slot B only.
       Clear one programmed bit without sector erase. */

    uint32_t corrupt_address =
        STORAGE_BASE +
        reader.slot_bytes +
        W25Q512JV_SECTOR_BYTES;

    uint8_t original_byte;

    if (!w25q512jv_read(
            &raw_flash,
            corrupt_address,
            &original_byte,
            1))
    {
        return false;
    }

    if (original_byte == 0U)
        return false;

    uint8_t corrupted_byte =
        (uint8_t)(original_byte &
                  (original_byte - 1U));

    if (!w25q512jv_program_page(
            &raw_flash,
            corrupt_address,
            &corrupted_byte,
            1))
    {
        return false;
    }

    uint8_t actual_byte;

    if (!w25q512jv_read(
            &raw_flash,
            corrupt_address,
            &actual_byte,
            1) ||
        actual_byte != corrupted_byte ||
        actual_byte == original_byte)
    {
        return false;
    }

    printf("Corrupted address: 0x%06lX\n",
           (unsigned long)corrupt_address);

    printf("Original byte: 0x%02X\n", original_byte);
    printf("Corrupted byte: 0x%02X\n", actual_byte);

    printf("Physical corruption injected: PASS\n");

    if (!report("Corrupted slot rejected; original recovered",
                verify_original()))
    {
        return false;
    }

    printf("\nM07 AUTOMATED TESTS: PASS\n");

    return true;
}

static bool stage_interrupted_write(void)
{
    printf("\n--- M07-E: Interrupted update ---\n");

    if (!prepare_candidate(INTERRUPTED_SEED, 76U))
        return false;

    PvExecutionSample sample;

    bool read_blocked =
        !qspi_nor_validated_storage_read_sample(
            0, &sample, &writer);

    if (!writer.writing ||
        writer.write_slot != 1 ||
        writer.page_used != 24U ||
        !read_blocked)
    {
        return false;
    }

    printf("Staged samples: %lu\n",
           (unsigned long)writer.sample_count);

    printf("Payload bytes still buffered in RAM: %u\n",
           (unsigned)writer.page_used);

    printf("Commit operation: NOT EXECUTED\n");

    printf("Original trajectory remains in Slot A\n");

    printf("\n=======================================\n");
    printf(" READY FOR PHYSICAL POWER REMOVAL\n");
    printf(" UNPLUG THE USB CABLE NOW\n");
    printf("=======================================\n");

    fflush(stdout);

    /* Deliberately do not commit or abort.
       Wait with the transaction still open. */

    while (1)
    {
        vTaskDelay(pdMS_TO_TICKS(100));
    }

    return true;
}

static bool interrupted_write_evidence(void)
{
    /* Slot B must have an erased header sector and
       512 complete samples from the interrupted write. */

    uint32_t slot_b =
        STORAGE_BASE + reader.slot_bytes;

    uint8_t header[256];

    for (uint32_t offset = 0;
         offset < W25Q512JV_SECTOR_BYTES;
         offset += sizeof(header))
    {
        if (!w25q512jv_read(
                &raw_flash, slot_b + offset,
                header, sizeof(header)))
        {
            return false;
        }

        for (unsigned i = 0; i < sizeof(header); i++)
        {
            if (header[i] != 0xFFU)
                return false;
        }
    }

    uint32_t payload =
        slot_b + W25Q512JV_SECTOR_BYTES;

    for (uint32_t first = 0; first < 512U;
         first += READ_BATCH)
    {
        if (!w25q512jv_read(
                &raw_flash,
                payload + first * sizeof(PvExecutionSample),
                (uint8_t *)batch,
                sizeof(batch)))
        {
            return false;
        }

        for (uint32_t k = 0; k < READ_BATCH; k++)
        {
            PvExecutionSample expected =
                make_sample(first + k, INTERRUPTED_SEED);

            if (memcmp(&expected, &batch[k],
                       sizeof(expected)) != 0)
            {
                return false;
            }
        }
    }

    return true;
}

void app_main(void)
{
    printf("\n");
    printf("=======================================\n");
    printf(" M07 - CRC AND POWER-LOSS RECOVERY\n");
    printf("=======================================\n");

    printf("Startup mode: READ ONLY\n");

    if (!esp32_spi_bus_make(&bus) ||
        !qspi_nor_validated_storage_set_bus(&bus) ||
        !w25q512jv_init(&raw_flash, &bus))
    {
        printf("Flash initialization: FAIL\n");
        return;
    }

    printf("Flash initialization: PASS\n");

    if (!report("Original trajectory recovery",
                verify_original()))
    {
        printf("M07 RECOVERY RESULT: FAIL\n");
        printf("Fault injection disabled\n");
        return;
    }

    if (interrupted_write_evidence())
    {
        printf("\n--- Interrupted update evidence ---\n");
        printf("Uncommitted Slot B header: ERASED\n");
        printf("Staged samples physically stored: 512/512\n");
        printf("Incomplete trajectory rejected: PASS\n");
        printf("Previous trajectory preserved: PASS\n");
        printf("M07 POWER-LOSS RECOVERY: PASS\n");
    }
    else
    {
        printf("No matching interrupted-write evidence\n");
    }

    printf("\nAvailable serial commands:\n");
    printf("t - Run automated fault tests\n");
    printf("p - Stage interrupted update\n");

    while (1)
    {
        int command = getchar();

        if (command == 't')
        {
            automated_passed = run_automated_tests();

            if (!automated_passed)
                printf("M07 AUTOMATED TESTS: FAIL\n");
        }
        else if (command == 'p')
        {
            if (!automated_passed)
            {
                printf("Run command t successfully first\n");
            }
            else if (!stage_interrupted_write())
            {
                printf("Interrupted update staging: FAIL\n");
            }
        }
        else if (command == EOF)
        {
            clearerr(stdin);
        }

        vTaskDelay(pdMS_TO_TICKS(50));
    }
}
