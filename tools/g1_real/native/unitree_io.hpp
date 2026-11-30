#pragma once

#include "state_machine.hpp"
#include <memory>

namespace atlas::g1 {

// Construction subscribes to measurements only. The owner separately checks
// the motion service and arms the sole command channel after handoff.
class UnitreeIO {
  public:
    UnitreeIO(const std::string &interface, int domain, const std::string &odom_topic);
    ~UnitreeIO();
    std::optional<Snapshot> latest() const;
    std::string check_mode();
    void release_mode();
    void open_writer();
    bool write(const Command &command);

  private:
    struct Impl;
    std::unique_ptr<Impl> io_;
};

} // namespace atlas::g1
