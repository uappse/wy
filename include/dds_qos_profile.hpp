#pragma once
#include <dds/dds.hpp>
#include <string>

namespace dds_qos_profile {

// Writer QoS
inline dds::pub::qos::DataWriterQos pub_qos_for(const std::string& topic_name) {
    dds::pub::qos::DataWriterQos qos;   // 默认构造 — 兼容所有版本
    // joint_state 等默认 (实时观察)
    qos << dds::core::policy::Reliability::BestEffort()
        << dds::core::policy::History::KeepLast(1)
        << dds::core::policy::Durability::Volatile();
    return qos;
}


// Reader QoS
inline dds::sub::qos::DataReaderQos sub_qos_for(const std::string& topic_name) {
    dds::sub::qos::DataReaderQos qos;   // 默认构造 — 兼容所有版本
    qos << dds::core::policy::Reliability::BestEffort()
        << dds::core::policy::History::KeepLast(1)
        << dds::core::policy::Durability::Volatile();
    return qos;
}

} // namespace dds_qos_profile
