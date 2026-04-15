#pragma once
#include <dds/dds.hpp>
#include <memory>
#include <string>
#include "dds_qos_profile.hpp"

template <typename MsgT>
class DDSChannelPublisher {
public:
    explicit DDSChannelPublisher(const std::string& topic, unsigned int domain_id = 0)
        : topic_name_(topic),
          participant_(dds::domain::DomainParticipant(domain_id)),
          publisher_(dds::pub::Publisher(participant_))
    {}

    // 初始化（创建 topic & writer）
    void InitChannel() {

        topic_ = std::make_shared<dds::topic::Topic<MsgT>>(participant_, topic_name_);

        auto qos = dds_qos_profile::pub_qos_for(topic_name_);
 
        writer_ = std::make_shared<dds::pub::DataWriter<MsgT>>(publisher_, *topic_, qos);
    }

    // 直接写入消息（同步）
    void Write(const MsgT& msg) {
        if (!writer_) return;
        writer_->write(msg);
    }

private:
    std::string topic_name_;
    dds::domain::DomainParticipant participant_;
    dds::pub::Publisher publisher_;
    std::shared_ptr<dds::topic::Topic<MsgT>> topic_;
    std::shared_ptr<dds::pub::DataWriter<MsgT>> writer_;
};
