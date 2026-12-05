//! Tiny opt-in frame profiler. Enabled with `FASTVIZ_PROFILE=1`; prints the
//! average time per stage every 2 s.

use std::time::Instant;

pub struct Prof {
    pub enabled: bool,
    names: Vec<&'static str>,
    sums: Vec<f64>,
    frames: u32,
    window_start: Instant,
    t: Instant,
}

impl Default for Prof {
    fn default() -> Self {
        Prof {
            enabled: std::env::var("FASTVIZ_PROFILE").is_ok(),
            names: Vec::new(),
            sums: Vec::new(),
            frames: 0,
            window_start: Instant::now(),
            t: Instant::now(),
        }
    }
}

impl Prof {
    /// Restart the stopwatch without recording.
    pub fn start(&mut self) {
        self.t = Instant::now();
    }

    /// Record time since the last `start`/`mark` under `name`.
    pub fn mark(&mut self, name: &'static str) {
        if !self.enabled {
            return;
        }
        let now = Instant::now();
        let ms = (now - self.t).as_secs_f64() * 1e3;
        self.t = now;
        match self.names.iter().position(|n| *n == name) {
            Some(i) => self.sums[i] += ms,
            None => {
                self.names.push(name);
                self.sums.push(ms);
            }
        }
    }

    pub fn end_frame(&mut self) {
        if !self.enabled {
            return;
        }
        self.frames += 1;
        let secs = self.window_start.elapsed().as_secs_f64();
        if secs >= 2.0 {
            let n = self.frames as f64;
            let total: f64 = self.sums.iter().sum::<f64>() / n;
            let mut s = format!("fps={:.1} frame={:.2}ms |", n / secs, secs * 1e3 / n);
            for (name, sum) in self.names.iter().zip(&self.sums) {
                s.push_str(&format!(" {name}={:.2}", sum / n));
            }
            s.push_str(&format!(" | timed={total:.2}"));
            eprintln!("[prof] {s}");
            self.sums.iter_mut().for_each(|v| *v = 0.0);
            self.frames = 0;
            self.window_start = Instant::now();
        }
    }
}
