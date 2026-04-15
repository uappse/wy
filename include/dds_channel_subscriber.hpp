#pragma once
#include <dds/dds.hpp>
#include <memory>
#include <string>
#include <functional>
#include <thread>
#include <atomic>
#include "dds_qos_profile.hpp"

template <typename MsgT>
class DDSChannelSubscriber {
public:
    using CallbackT = std::function<void(const MsgT&)>;

    explicit DDSChannelSubscriber(const std::string& topic, unsigned int domain_id = 0)
        : topic_name_(topic),
          participant_(dds::domain::DomainParticipant(domain_id)),
          subscriber_(dds::sub::Subscriber(participant_)),
          running_(false)
    {}

    void InitChannel(CallbackT cb) {
        callback_ = cb;
        topic_ = std::make_shared<dds::topic::Topic<MsgT>>(participant_, topic_name_);
        auto qos = dds_qos_profile::sub_qos_for(topic_name_);
        reader_ = std::make_shared<dds::sub::DataReader<MsgT>>(subscriber_, *topic_, qos);

        running_.store(true);
        recv_thread_ = std::thread([this]() { this->receiveLoop(); });
        recv_thread_.detach();
    }

    ~DDSChannelSubscriber() {
        running_.store(false);
        // reader/participant cleanup by destructor
    }

private:
    void receiveLoop() {
        while (true) {
            try {
                auto samples = reader_->take();
                for (auto &s : samples) {
                    if (s.info().valid() && callback_) {
                        callback_(s.data());
                    }
                }
            } catch (...) {
            
            }
            // small sleep to avoid busy wait (adjustable)
            std::this_thread::sleep_for(std::chrono::microseconds(500));
        }
    }

private:
    std::string topic_name_;
    CallbackT callback_;
    dds::domain::DomainParticipant participant_;
    dds::sub::Subscriber subscriber_;
    std::shared_ptr<dds::topic::Topic<MsgT>> topic_;
    std::shared_ptr<dds::sub::DataReader<MsgT>> reader_;
    std::thread recv_thread_;
    std::atomic<bool> running_;
};

