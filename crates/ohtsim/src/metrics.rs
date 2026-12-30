//! Run statistics. This is the scoreboard: comparing two weight profiles is
//! only meaningful against these numbers on an identical job stream.

#[derive(Clone, Debug, Default)]
pub struct Metrics {
    pub ticks: u64,
    pub lots_created: u64,
    /// Arrivals refused because the fab was at its WIP cap. Demand that the
    /// line declined to admit, as distinct from demand that never came.
    pub arrivals_deferred: u64,
    pub lots_completed: u64,
    /// Cycle time (creation -> done) per completed lot, in ticks, kept in
    /// sorted order. Sorted on insert rather than on read because the browser
    /// asks for the p95 every frame, and cloning and sorting this per frame was
    /// a cost that grew with the length of the run.
    pub cycle_times: Vec<u64>,
    /// Running total of the above, so the mean needs no scan.
    cycle_total: u64,
    /// Vehicle-ticks spent on a job (`Vehicle::has_job`).
    pub vehicle_busy_ticks: u64,
    /// Vehicle-ticks spent driving with no job (`World::is_repositioning`).
    pub vehicle_reposition_ticks: u64,
    pub vehicle_tick_capacity: u64,
    /// Per machine: ticks with nothing in process. Source and sink accrue
    /// none (`Machine::is_virtual`).
    pub machine_idle_ticks: Vec<u64>,
    pub machine_names: Vec<String>,
    pub deadlock_events: u64,
    /// Times the fab entered a *resource* deadlock: pending work exists, none
    /// of it has anywhere legal to go, and nothing is in flight to change that.
    /// Distinct from `deadlock_events`, which is about vehicles blocking each
    /// other on the track. Counted once per episode, not once per tick.
    pub resource_deadlock_events: u64,
    /// Ticks spent inside such an episode, so a brief stall and a permanent
    /// one are distinguishable.
    pub resource_deadlock_ticks: u64,
    /// Times a vehicle stayed blocked past `stuck_threshold` and had its route
    /// thrown away and recomputed. Counts *events*, not distinct vehicles: one
    /// vehicle in a bad spot can trigger recovery repeatedly.
    pub stuck_vehicle_events: u64,
    pub cycles_rotated: u64,
    /// Boats launched by batch tools, and the lots they carried between them.
    /// Their ratio is the mean boat fill: the number a max-wait policy is
    /// trading against lot waiting time.
    pub boats_launched: u64,
    pub boat_lots: u64,
    /// Running total of the unassigned-job backlog, sampled every tick. A
    /// total rather than the samples: nothing needs the distribution, and
    /// keeping one entry per tick meant both unbounded memory and a mean that
    /// cost a full scan every time the UI drew a frame.
    backlog_total: u64,
}

impl Metrics {
    /// Metrics sized for a fab with these machines. The running totals behind
    /// the mean values are private, so this exists rather than a struct literal
    /// with `..Default::default()`.
    pub fn for_machines(names: Vec<String>) -> Metrics {
        Metrics {
            machine_idle_ticks: vec![0; names.len()],
            machine_names: names,
            ..Default::default()
        }
    }
}

fn percentile(sorted: &[u64], p: f64) -> u64 {
    if sorted.is_empty() {
        return 0;
    }
    let idx = ((sorted.len() - 1) as f64 * p).round() as usize;
    sorted[idx]
}

impl Metrics {
    /// Mean lots per boat launched, or 0 before the first launch.
    pub fn mean_boat_fill(&self) -> f64 {
        if self.boats_launched == 0 {
            return 0.0;
        }
        self.boat_lots as f64 / self.boats_launched as f64
    }

    pub fn throughput_per_1k_ticks(&self) -> f64 {
        if self.ticks == 0 {
            return 0.0;
        }
        self.lots_completed as f64 * 1000.0 / self.ticks as f64
    }

    /// Share of vehicle time spent on a job.
    pub fn utilisation(&self) -> f64 {
        if self.vehicle_tick_capacity == 0 {
            return 0.0;
        }
        self.vehicle_busy_ticks as f64 / self.vehicle_tick_capacity as f64
    }

    /// Share of vehicle time spent driving with no job. Not part of
    /// utilisation: a repositioning vehicle is free to take work. Under
    /// prepositioning this is a large fraction of the fleet's time.
    pub fn reposition_share(&self) -> f64 {
        if self.vehicle_tick_capacity == 0 {
            return 0.0;
        }
        self.vehicle_reposition_ticks as f64 / self.vehicle_tick_capacity as f64
    }

    pub fn mean_cycle_time(&self) -> f64 {
        if self.cycle_times.is_empty() {
            return 0.0;
        }
        self.cycle_total as f64 / self.cycle_times.len() as f64
    }

    /// The tail matters more than the mean; a policy that fixes the average by
    /// starving a few lots is a bad policy. Cheap, because `cycle_times` is
    /// kept sorted.
    pub fn p95_cycle_time(&self) -> u64 {
        percentile(&self.cycle_times, 0.95)
    }

    /// Record a completed lot's cycle time, keeping the series sorted.
    pub fn record_cycle(&mut self, ticks: u64) {
        let at = self.cycle_times.partition_point(|&c| c < ticks);
        self.cycle_times.insert(at, ticks);
        self.cycle_total += ticks;
    }

    /// Sample the unassigned-job backlog for this tick.
    pub fn record_backlog(&mut self, pending: usize) {
        self.backlog_total += pending as u64;
    }

    pub fn mean_backlog(&self) -> f64 {
        if self.ticks == 0 {
            return 0.0;
        }
        self.backlog_total as f64 / self.ticks as f64
    }

    pub fn report(&self) -> String {
        let mut s = String::new();
        s.push_str(&format!("ticks                {}\n", self.ticks));
        s.push_str(&format!("lots created         {}\n", self.lots_created));
        s.push_str(&format!(
            "arrivals deferred    {}\n",
            self.arrivals_deferred
        ));
        s.push_str(&format!("lots completed       {}\n", self.lots_completed));
        s.push_str(&format!(
            "throughput           {:.2} lots / 1000 ticks\n",
            self.throughput_per_1k_ticks()
        ));
        s.push_str(&format!(
            "cycle time  mean     {:.1} ticks\n",
            self.mean_cycle_time()
        ));
        s.push_str(&format!(
            "cycle time  p95      {} ticks\n",
            self.p95_cycle_time()
        ));
        s.push_str(&format!(
            "vehicle utilisation  {:.1}% on a job\n",
            self.utilisation() * 100.0
        ));
        s.push_str(&format!(
            "repositioning        {:.1}% driving with no job\n",
            self.reposition_share() * 100.0
        ));
        s.push_str(&format!(
            "mean backlog         {:.2} jobs\n",
            self.mean_backlog()
        ));
        if self.boats_launched > 0 {
            s.push_str(&format!(
                "boat fill (mean)     {:.2} lots over {} boats\n",
                self.mean_boat_fill(),
                self.boats_launched
            ));
        }
        s.push_str(&format!("cycles rotated       {}\n", self.cycles_rotated));
        s.push_str(&format!("deadlock events      {}\n", self.deadlock_events));
        s.push_str(&format!(
            "resource deadlocks   {} ({} ticks)\n",
            self.resource_deadlock_events, self.resource_deadlock_ticks
        ));
        s.push_str(&format!(
            "stuck recoveries     {}\n",
            self.stuck_vehicle_events
        ));

        if !self.machine_idle_ticks.is_empty() && self.ticks > 0 {
            s.push_str("\nmost idle tools\n");
            let mut rows: Vec<(f64, &str)> = self
                .machine_idle_ticks
                .iter()
                .enumerate()
                .map(|(i, &t)| {
                    let name = self.machine_names.get(i).map(|s| s.as_str()).unwrap_or("?");
                    (t as f64 / self.ticks as f64 * 100.0, name)
                })
                .collect();
            rows.sort_by(|a, b| b.0.partial_cmp(&a.0).unwrap_or(std::cmp::Ordering::Equal));
            for (pct, name) in rows.iter().take(8) {
                s.push_str(&format!("  {:<16} {:>5.1}% idle\n", name, pct));
            }
        }
        s
    }
}
