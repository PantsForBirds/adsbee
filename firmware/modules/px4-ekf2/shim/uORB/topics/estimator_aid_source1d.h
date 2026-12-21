// adsbee shim: plain struct for PX4 msg/EstimatorAidSource1d.msg (PX4 v1.18.0), written by hand from the
// .msg so the EKF core builds without uORB. Field order and types follow the message; no uORB metadata.
#pragma once
#include <cstdint>

struct estimator_aid_source1d_s {
    uint64_t timestamp;
    uint64_t timestamp_sample;
    uint8_t estimator_instance;
    uint32_t device_id;
    uint64_t time_last_fuse;
    float observation;
    float observation_variance;
    float innovation;
    float innovation_filtered;
    float innovation_variance;
    float test_ratio;
    float test_ratio_filtered;
    bool innovation_rejected;
    bool fused;
};
