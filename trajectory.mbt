///|
/// Timestamp in seconds, position in meters and heading in radians.
pub(all) struct Sample {
  t : Double
  x : Double
  y : Double
  heading : Double
}

///|
/// Summary for a commanded straight run, relative to the first pose.
pub struct Summary {
  duration_s : Double
  path_length_m : Double
  mean_speed_mps : Double
  forward_progress_m : Double
  terminal_cross_track_m : Double
  mean_signed_cross_track_m : Double
  rms_cross_track_m : Double
  max_abs_cross_track_m : Double
  terminal_heading_error_rad : Double
  mean_abs_heading_error_rad : Double
  total_abs_turn_rad : Double
  reverse_distance_m : Double
  stall_fraction : Double
}

///|
fn wrap_angle(theta : Double) -> Double {
  @math.atan2(@math.sin(theta), @math.cos(theta))
}

///|
fn valid(s : Sample) -> Bool {
  s.t.is_finite() && s.x.is_finite() && s.y.is_finite() && s.heading.is_finite()
}

///|
/// Analyze a sequence with irregular sampling. Stops are classified using the
/// interval's average speed, <= stall_speed_mps. At least two strictly
/// increasing finite samples are required. O(n) time, O(1) extra memory.
pub fn analyze(
  samples : Array[Sample],
  stall_speed_mps : Double,
) -> Result[Summary, String] {
  if samples.length() < 2 {
    return Err("at least two samples required")
  }
  if !stall_speed_mps.is_finite() || stall_speed_mps < 0.0 {
    return Err("invalid stall speed")
  }
  let start = samples[0]
  if !valid(start) {
    return Err("non-finite sample")
  }
  let ux = @math.cos(start.heading)
  let uy = @math.sin(start.heading)
  let mut dist = 0.0
  let mut cross_area = 0.0
  let mut cross_sq_area = 0.0
  let mut cross_max = 0.0
  let mut heading_area = 0.0
  let mut turning = 0.0
  let mut reverse = 0.0
  let mut stalled = 0.0
  let mut prev_cross = 0.0
  let mut prev_error = 0.0
  let mut prev = start
  for i = 1; i < samples.length(); i = i + 1 {
    let cur = samples[i]
    if !valid(cur) {
      return Err("non-finite sample")
    }
    let dt = cur.t - prev.t
    if !dt.is_finite() || dt <= 0.0 {
      return Err("timestamps must strictly increase")
    }
    let dx = cur.x - prev.x
    let dy = cur.y - prev.y
    let segment = (dx * dx + dy * dy).sqrt()
    let speed = segment / dt
    let cross = -uy * (cur.x - start.x) + ux * (cur.y - start.y)
    let error = wrap_angle(cur.heading - start.heading)
    let turn = wrap_angle(cur.heading - prev.heading)
    if !speed.is_finite() ||
      !cross.is_finite() ||
      !error.is_finite() ||
      !turn.is_finite() {
      return Err("numeric overflow")
    }
    dist = dist + segment
    cross_area = cross_area + dt * (prev_cross + cross) / 2.0
    cross_sq_area = cross_sq_area +
      dt * (prev_cross * prev_cross + prev_cross * cross + cross * cross) / 3.0
    if cross.abs() > cross_max {
      cross_max = cross.abs()
    }
    heading_area = heading_area + dt * (prev_error.abs() + error.abs()) / 2.0
    turning = turning + turn.abs()
    let forward = ux * dx + uy * dy
    if forward < 0.0 {
      reverse = reverse - forward
    }
    if speed <= stall_speed_mps {
      stalled = stalled + dt
    }
    prev_cross = cross
    prev_error = error
    prev = cur
  }
  let duration = prev.t - start.t
  let progress = ux * (prev.x - start.x) + uy * (prev.y - start.y)
  let rms = (cross_sq_area / duration).sqrt()
  let mean_cross = cross_area / duration
  let mean_heading = heading_area / duration
  let speed = dist / duration
  let stall = stalled / duration
  for
    v in [
      duration, progress, rms, mean_cross, mean_heading, speed, stall, turning, reverse,
      dist,
    ] {
    if !v.is_finite() {
      return Err("numeric overflow")
    }
  }
  Ok({
    duration_s: duration,
    path_length_m: dist,
    mean_speed_mps: speed,
    forward_progress_m: progress,
    terminal_cross_track_m: prev_cross,
    mean_signed_cross_track_m: mean_cross,
    rms_cross_track_m: rms,
    max_abs_cross_track_m: cross_max,
    terminal_heading_error_rad: prev_error,
    mean_abs_heading_error_rad: mean_heading,
    total_abs_turn_rad: turning,
    reverse_distance_m: reverse,
    stall_fraction: stall,
  })
}
