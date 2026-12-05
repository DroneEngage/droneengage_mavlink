#ifndef FCB_TRACKER_LOGIC_NULL_H_
#define FCB_TRACKER_LOGIC_NULL_H_

#include "fcb_tracker_logic.hpp"

namespace de {
namespace fcb {
namespace tracking {

/**
 * @brief the no-op tracker for vehicle types that have no tracking
 *  logic (rover, boat, unsupported - MV-0031). getTracker() returns it
 *  so those types no longer fall onto the plane logic; every callback
 *  is inert, so a tracking message on such a vehicle changes nothing.
 */
class CTrackerNullLogic : public CTrackerLogic {
public:
  static CTrackerNullLogic &getInstance() {
    static CTrackerNullLogic instance;

    return instance;
  }

  CTrackerNullLogic(CTrackerNullLogic const &) = delete;
  void operator=(CTrackerNullLogic const &) = delete;

private:
  CTrackerNullLogic() {}

public:
  ~CTrackerNullLogic() {}

  void onTrack(const double x, const double yz) override {
    (void)x;
    (void)yz;
  }

protected:
  void readConfigParameters() override {}
};
} // namespace tracking
} // namespace fcb
} // namespace de

#endif // FCB_TRACKER_LOGIC_NULL_H_
