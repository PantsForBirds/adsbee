// adsbee shim: plain struct for PX4 msg/EstimatorAidSource3d.msg (PX4 v1.18.0), written by hand from the
// .msg so the EKF core builds without uORB. Field order and types follow the message; no uORB metadata.
#pragma once
#include <cstdint>

struct estimator_aid_source3d_s {
    uint64_t timestamp;
    uint64_t timestamp_sample;
    uint8_t estimator_instance;
    uint32_t device_id;
    uint64_t time_last_fuse;
    float observation[3];
    float observation_variance[3];
    float innovation[3];
    float innovation_filtered[3];
    float innovation_variance[3];
    float test_ratio[3];
    float test_ratio_filtered[3];
    bool innovation_rejected;
    bool fused;
};
