///|
fn s(
  t : Double,
  x : Double,
  y : Double,
  heading : Double,
) -> @trajectory.Sample {
  { t, x, y, heading, }
}

///|
fn near(a : Double, b : Double) -> Unit raise Error {
  assert_true((a - b).abs() < 1.0e-8)
}

///|
fn get(
  samples : Array[@trajectory.Sample],
  stall : Double,
) -> @trajectory.Summary raise Error {
  match @trajectory.analyze(samples, stall) {
    Ok(r) => r
    Err(msg) => fail(msg)
  }
}

///|
test "straight and irregular samples" {
  let r = get([s(0, 0, 0, 0), s(0.4, 0.4, 0, 0), s(2, 2, 0, 0)], 0.05)
  near(r.mean_speed_mps, 1)
  near(r.path_length_m, 2)
  near(r.forward_progress_m, 2)
  near(r.rms_cross_track_m, 0)
  near(r.stall_fraction, 0)
}

///|
test "exact linear cross-track integral and shifted origin" {
  let r = get([s(8, 10, 10, 0), s(10, 12, 12, 0)], 0.0)
  near(r.terminal_cross_track_m, 2)
  near(r.mean_signed_cross_track_m, 1)
  near(r.rms_cross_track_m, (4.0 / 3.0).sqrt())
  near(r.path_length_m, 8.0.sqrt())
}

///|
test "initial heading rotates reference frame" {
  let p = 1.5707963267948966
  let r = get([s(0, 3, 4, p), s(1, 3, 5, p), s(2, 3, 7, p)], 0.0)
  near(r.forward_progress_m, 3)
  near(r.terminal_cross_track_m, 0)
  near(r.total_abs_turn_rad, 0)
}

///|
test "wrap at pi boundary" {
  let r = get([s(0, 0, 0, 3.13), s(1, -1, 0, -3.13)], 0.0)
  near(r.terminal_heading_error_rad, 6.283185307179586 - 6.26)
  near(r.total_abs_turn_rad, 6.283185307179586 - 6.26)
}

///|
test "reverse motion and time weighted stalls" {
  let r = get(
    [s(0, 0, 0, 0), s(1, 1, 0, 0), s(4, 1, 0, 0), s(5, 0, 0, 0)],
    0.05,
  )
  near(r.reverse_distance_m, 1)
  near(r.forward_progress_m, 0)
  near(r.stall_fraction, 0.6)
  near(r.mean_speed_mps, 0.4)
}

///|
test "subdivision invariance for linear cross-track" {
  let a = get([s(0, 0, 0, 0), s(4, 4, 2, 0)], 0.0)
  let b = get([s(0, 0, 0, 0), s(1, 1, 0.5, 0), s(4, 4, 2, 0)], 0.0)
  near(a.rms_cross_track_m, b.rms_cross_track_m)
  near(a.mean_signed_cross_track_m, b.mean_signed_cross_track_m)
  near(a.path_length_m, b.path_length_m)
}

///|
test "reject invalid data" {
  assert_true(@trajectory.analyze([], 0.0) is Err(_))
  assert_true(
    @trajectory.analyze([s(0, 0, 0, 0), s(0, 1, 0, 0)], 0.0) is Err(_),
  )
  assert_true(
    @trajectory.analyze([s(1, 0, 0, 0), s(0, 1, 0, 0)], 0.0) is Err(_),
  )
  assert_true(
    @trajectory.analyze([s(0, 0, 0, 0), s(1, 1, 0, 0)], -0.1) is Err(_),
  )
  assert_true(
    @trajectory.analyze([s(0, 0, 0, 0), s(1, 0.0 / 0.0, 0, 0)], 0.0) is Err(_),
  )
}
