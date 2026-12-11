
#ifndef TRAJECTORY_STORAGE_TYPES_H
#define TRAJECTORY_STORAGE_TYPES_H

#include <stdbool.h>
#include <stddef.h>
#include <stdint.h>

/* Original repository configuration */

typedef double real_t;

#define PATH_VALIDATION_DOF              6
#define PATH_VALIDATION_SAMPLE_PERIOD_US (2000UL)
#define PATH_VALIDATION_SAMPLE_PERIOD_S  (0.002)

#define TEACHING_MAX_SEGMENTS 32U
#define TEACH_SEGMENT_LINE    1U

/* Original six-axis execution sample */

typedef struct
{
    int32_t target_position_units[PATH_VALIDATION_DOF];

} PvExecutionSample;

_Static_assert(sizeof(PvExecutionSample) == 24,
               "Execution sample must be 24 bytes");

/* Original segment metadata */

typedef struct
{
    uint32_t first_sample;
    uint32_t sample_count;
    uint8_t segment_type;
    uint8_t reserved;

} PvSegmentIndex;

/* Original validated trajectory metadata */

typedef struct
{
    uint32_t program_id;
    uint32_t source_revision;
    uint32_t source_crc;

    uint32_t artifact_crc;
    uint32_t sample_data_crc;

    uint32_t sample_count;
    uint16_t segment_count;

    uint32_t sample_period_us;

    real_t duration_s;
    real_t path_length_m;

    PvSegmentIndex segments[TEACHING_MAX_SEGMENTS];

} ValidatedTrajectory;

/* Original storage callback interface */

typedef bool (*PvStorageBeginFn)(void *context);

typedef bool (*PvStorageWriteFn)(
    uint32_t sample_index,
    const PvExecutionSample *sample,
    void *context
);

typedef enum
{
    PV_STORAGE_TRY_ACCEPTED = 0,
    PV_STORAGE_TRY_BUSY,
    PV_STORAGE_TRY_FAILED

} PvStorageTryResult;

typedef PvStorageTryResult (*PvStorageTryWriteFn)(
    uint32_t sample_index,
    const PvExecutionSample *sample,
    void *context
);

typedef PvStorageTryResult (*PvStorageTryCommitFn)(
    const ValidatedTrajectory *metadata,
    void *context
);

typedef bool (*PvStorageCommitFn)(
    const ValidatedTrajectory *metadata,
    void *context
);

typedef void (*PvStorageAbortFn)(void *context);

typedef struct
{
    PvStorageBeginFn begin;
    PvStorageWriteFn write_sample;
    PvStorageCommitFn commit;
    PvStorageAbortFn abort;

    PvStorageTryWriteFn try_write_sample;
    PvStorageTryCommitFn try_commit;

    uint32_t capacity_samples;
    void *context;

} PathValidationStorage;

#endif
