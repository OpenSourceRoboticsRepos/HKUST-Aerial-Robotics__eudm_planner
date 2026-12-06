  // ---- Replication shim (inserted by the eudm_planner replication Dockerfile) ----
  // Pre-EPSILON (ICRA 2020) signature used by HKUST-Aerial-Robotics/eudm_planner:
  // MOBIL lateral-behavior prediction returned as a set of <probability, behavior>.
  ErrorType MobilRuleBasedBehaviorPrediction(
      const common::Vehicle &vehicle, const common::VehicleSet &nearby_vehicles,
      std::set<std::pair<decimal_t, common::LateralBehavior>> *res) {
    common::ProbDistOfLatBehaviors dist;
    if (MobilRuleBasedBehaviorPrediction(vehicle, nearby_vehicles, &dist) !=
        kSuccess) {
      return kWrongStatus;
    }
    res->clear();
    for (const auto &e : dist.probs) res->insert(std::make_pair(e.second, e.first));
    return kSuccess;
  }
  // ---- end replication shim ----
