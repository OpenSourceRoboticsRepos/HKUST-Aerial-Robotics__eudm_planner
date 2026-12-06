  // ---- Replication shim (inserted by the eudm_planner replication Dockerfile) ----
  // Pre-EPSILON (ICRA 2020) signatures used by HKUST-Aerial-Robotics/eudm_planner:
  // lane + desired velocity instead of StateTransformer + param.idm_param.kDesiredVelocity.
  static ErrorType PropagateOnce(const common::Lane& lane,
                                 const decimal_t& desired_vel,
                                 const common::Vehicle& ego_vehicle,
                                 const decimal_t& dt, const Param& param,
                                 State* desired_state) {
    common::StateTransformer stf(lane);
    Param p = param;
    p.idm_param.kDesiredVelocity = desired_vel;
    common::Vehicle no_leading;  // id == kInvalidAgentId -> free-road IDM
    return PropagateOnce(stf, ego_vehicle, no_leading, dt, p, desired_state);
  }
  static ErrorType PropagateOnce(const common::Lane& lane,
                                 const decimal_t& desired_vel,
                                 const common::Vehicle& ego_vehicle,
                                 const decimal_t& dt,
                                 const common::Vehicle& leading_vehicle,
                                 const Param& param, State* desired_state) {
    common::StateTransformer stf(lane);
    Param p = param;
    p.idm_param.kDesiredVelocity = desired_vel;
    return PropagateOnce(stf, ego_vehicle, leading_vehicle, dt, p, desired_state);
  }
  // ---- end replication shim ----
