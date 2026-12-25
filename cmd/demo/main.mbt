///|
fn main {
  let samples : Array[@traj.Sample] = [
    { t: 0, x: 0, y: 0, heading: 0, },
    { t: 0.5, x: 0.5, y: 0.1, heading: 0.05, },
    { t: 1.5, x: 1.5, y: 0.2, heading: 0.1, },
    { t: 2.0, x: 1.5, y: 0.2, heading: 0.1, },
  ]
  match @traj.analyze(samples, 0.05) {
    Ok(r) => {
      println("duration(s): \{r.duration_s}")
      println("path(m): \{r.path_length_m}")
      println("forward(m): \{r.forward_progress_m}")
      println("cross-track RMS(m): \{r.rms_cross_track_m}")
      println("stall fraction: \{r.stall_fraction}")
    }
    Err(msg) => println("error: \{msg}")
  }
}
