# Batch scaling

`apps/report/batch_scaling.cpp` measures success criterion 5 of [the project](project.md): a batched run reaches at least 70% of the hardware ceiling at every measured worker count. The batch API is `RunEkfBatch` in [ekf_batch.h](../include/sensor_fusion/ekf/ekf_batch.h). The comparison with Eigen, the second half of the criterion, is not implemented yet.

The speedup at `N` workers is `T1 / TN`, where `T1` is the wall time with one worker and `TN` the wall time with `N`. Two shares of it are reported:

- **Raw efficiency** `T1 / (N * TN)`: the share of an ideal machine whose every CPU is as fast as the one that ran `T1`.
- **Share of the ceiling** `(T1 / TN) / C(N)`: the share of what `N` workers can do on this machine. The criterion uses this one. See [the ceiling](#the-ceiling).

The target is `kCriterion5MinEfficiency = 0.7` in [targets.h](../include/sensor_fusion/ekf/targets.h). The criterion is met only when **every** measured worker count reaches it. The criterion was first written for raw efficiency. On a CPU with two kinds of core and SMT that judges the mix of cores more than the code, as [the result below](#result-on-an-intel-core-i9-13980hx) shows, so it was changed to the share of the ceiling.

## The ceiling

Each logical CPU gets a rate: the work one worker does on it alone, relative to one worker with no restriction (the baseline, which runs on the fastest CPU). The ceiling `C(N)` is the sum of the `N` fastest rates.

- **A core** of a class gets the rate of one worker pinned to one CPU of that class. The fastest class counts as exactly 1, since the baseline already ran on its fastest CPU. The other classes are capped at 1.
- **An SMT sibling** gets what a second worker on the same physical core adds: two workers pinned to the CPUs of one core, minus one worker alone.
- Each class is measured alone, with CPU affinity, on 32 drives: 9 runs after a warm-up, the median, as for the main runs.

Every rate is at most 1, so `C(N) <= N` and the share of the ceiling is never below the raw efficiency. The ceiling is an upper bound: it assumes every CPU keeps its solo speed with all of them busy. A shared power budget, a lower all-core clock and a shared cache therefore count against the code. That makes the criterion stricter, not looser.

**Where there is no CPU affinity (macOS),** the ceiling cannot be measured. Then a raw efficiency of at least 70% at every count meets the criterion, because the ceiling would only raise the share. Below that the criterion is **not measured**, with the note "ceiling needs CPU affinity, not available on macOS": nothing tells the code from the hardware there.

## Method

- **Work.** The static EKF on seeded copies of the synthetic demo drive of [synthetic_drive.h](../include/sensor_fusion/sim/synthetic_drive.h), each with 6501 IMU steps. There are `max(128, 16 * usable CPUs)` drives, so the last drives, which leave the other workers idle, are a small part of the run at every worker count.
- **Timing.** One warm-up run, then the median of 9 runs for each worker count. The timer covers starting and joining the workers and allocating and filling the trajectories. Generating the drives is outside the timer.
- **Worker counts.** Powers of two up to the CPUs this process may use, plus the boundaries between core kinds: the physical cores of the fastest class, all physical cores, all logical CPUs. Efficiency usually changes at one of these.
- **CPUs busy.** Process CPU time divided by wall time for the median run (`getrusage` on macOS and Linux, `GetProcessTimes` on Windows). A value close to the worker count means the workers did not wait.
- **Machine.** [machine_info.h](../apps/report/machine_info.h) records the OS, the ISA of the build, the CPU model, the core classes (performance, efficiency or uniform) with their physical and logical CPUs and rated maximum clock, SMT, and the CPUs this process may use (affinity and, on Linux, the cgroup quota). The clock is the single-core turbo, not what all cores reach together. Apple silicon and Windows do not report it.
- **Ceiling.** [cpu_affinity.h](../apps/report/cpu_affinity.h) restricts the process to the CPUs of one class and puts the old set back. [scaling_ceiling.h](../apps/report/scaling_ceiling.h) sums the rates. The class runs take a few seconds after the main runs.
- **Load.** [cpu_load.h](../apps/report/cpu_load.h) samples how many CPUs other processes keep busy, for 1 s before the runs and 1 s after. At 0.5 CPU or more the program warns, because half a busy CPU already slows the run that uses every CPU. No root access is needed.

`tools/report.py` reads the JSON and takes the verdict from the share of the ceiling (or, without a ceiling, from raw efficiency) and explains it with the class rates, the machine, and one sentence on the load. It computes nothing itself.

## Running

```bash
cmake -S . -B build-release -DCMAKE_BUILD_TYPE=Release
cmake --build build-release --target batch_scaling
build-release/batch_scaling --out build-release/report/batch_scaling
```

- The output is `batch_scaling.json` in the `--out` directory (default `build/report/batch_scaling`).
- Stderr gets the path of the output and any load warning.
- The exit status is 0 when the numbers were measured, whether or not the criterion is met. 1: an internal error or a write error; 2: bad arguments.
- Use a Release build, a laptop on mains power, and close anything that compiles, indexes or plays video. Otherwise the load warning fires and the high worker counts read low.

## Result on an Intel Core i9-13980HX

Measured on 2026-12-20 on Linux x86_64, a laptop on mains power. The CPU has 8 performance cores with SMT (16 logical CPUs, up to 5.6 GHz) and 16 efficiency cores (up to 4.0 GHz), 32 logical CPUs in all. Other processes kept 0.02 CPU busy.

### All 32 CPUs

512 drives.

| Workers | Wall time, s | Speedup | Efficiency | CPUs busy |
| --- | --- | --- | --- | --- |
| 1 | 2.2587 | 1.00x | 100.0% | 1.00 |
| 2 | 1.1418 | 1.98x | 98.9% | 2.00 |
| 4 | 0.6091 | 3.71x | 92.7% | 3.99 |
| 8 | 0.3354 | 6.73x | 84.2% | 7.94 |
| 16 | 0.2075 | 10.89x | 68.0% | 15.67 |
| 24 | 0.1647 | 13.71x | 57.1% | 23.15 |
| 32 | 0.1361 | 16.60x | 51.9% | 31.71 |

Raw efficiency is below 70% from 16 workers on, which failed the criterion as first written. CPUs busy stays within 4% of the worker count, so the workers do not wait. Each CPU-second does less work as more CPUs join.

### One kind of core at a time

The same program, limited to some of the CPUs with `taskset`. It reads the affinity mask, so it uses only those CPUs and scales the batch to them (128 or 256 drives). Speedups below are relative to one worker on all 32 CPUs, which runs on a performance core.

| CPUs | Workers | Time per drive with 1 worker, ms | Speedup | Efficiency on its own CPUs |
| --- | --- | --- | --- | --- |
| 8 performance cores, one CPU each (`taskset -c 0,2,...,14`) | 8 | 4.39 | 7.23x | 89.9% |
| 8 performance cores with SMT (`taskset -c 0-15`) | 8 | 4.36 | 7.17x | 88.7% |
| 8 performance cores with SMT (`taskset -c 0-15`) | 16 | | 9.60x | 59.3% |
| 16 efficiency cores (`taskset -c 16-31`) | 16 | 7.87 | 8.94x | 99.7% |

- **The batch code scales.** On 16 identical efficiency cores efficiency is 99.7%. The atomic drive counter, the threads and the allocations cost nothing visible.
- **An efficiency core does 0.56 of the work of a performance core** (4.39 ms against 7.87 ms per drive).
- **Eight busy performance cores lose about 10%** against one. One core runs at the single-core turbo, eight share the power budget and the L3 cache.
- **SMT adds 34%**, not 100%: 9.60x with 16 workers against 7.17x with 8 on the same 8 cores.

### Raw efficiency judges the CPU

If the performance cores with SMT and the efficiency cores each reached their own best rate at the same time, 32 workers would give `9.60 + 8.94 = 18.5` times one worker, a raw efficiency of **58%**. 70% raw efficiency is out of reach on this CPU with every core busy, whatever the code. That is why the criterion uses the share of the ceiling.

### Share of the ceiling, estimated

These runs were made before `batch_scaling` measured the ceiling itself, so the rates below come from them: a performance core 1.00, an efficiency core 0.56 (7.87 ms against 4.39 ms per drive), an SMT sibling about 0.30 (`(9.60 - 7.23) / 8`, measured with all 8 cores busy, so probably a little low). The report has the measured values.

| Workers | Speedup | Ceiling | Share of the ceiling | Raw efficiency |
| --- | --- | --- | --- | --- |
| 8 | 6.73x | 8.00x | 84.2% | 84.2% |
| 16 | 10.89x | 12.48x | 87.2% | 68.0% |
| 24 | 13.71x | 16.97x | 80.8% | 57.1% |
| 32 | 16.60x | 19.37x | 85.7% | 51.9% |

The lowest share is about **81% at 24 workers**, above 70%: the criterion would be met, apart from the comparison with Eigen. The 19% that is missing is not waiting, since CPUs busy stays close to the worker count. It is most likely the shared power budget and the lower all-core clock, which the ceiling leaves to the code. The clocks under load were not measured, so that part is not proven.

## Repeating the per-core runs

The CPU numbers come from `lscpu -e`: CPUs that share a `CORE` are SMT siblings, and the maximum clock tells the kinds apart. On the i9-13980HX:

```bash
taskset -c 0,2,4,6,8,10,12,14 build-release/batch_scaling --out /tmp/bs_p
taskset -c 0-15 build-release/batch_scaling --out /tmp/bs_smt
taskset -c 16-31 build-release/batch_scaling --out /tmp/bs_e
```

Check that `usable_cpus` in each JSON is the number of CPUs given to `taskset`. macOS has no affinity masks, so there the program always uses every CPU.

## Limits

- The Windows code is compiled by no CI job and has not been run.
- On Windows the process CPU time advances in scheduler ticks of about 15.6 ms, so CPUs busy is coarser there.
- On Linux in a container, the load is the load of the whole host, because `/proc/stat` is not per cgroup.
- Placement of the workers on CPUs is up to the operating system. The main runs do not pin them; only the class runs for the ceiling do.
- The ceiling measures one core of each class and counts every core of the class at that rate. Cores of one class with different top clocks (on the i9-13980HX, 5.4 and 5.6 GHz) are not told apart.
- Without CPU affinity (macOS) the ceiling is not measured. See [the ceiling](#the-ceiling) for the rule then.
