# Customer demo: From parking plan to engineering evidence

**Length:** 5 minutes. **Audience:** ADAS engineering, validation and program leads.

Use the [step-by-step demo runbook](RUN_CUSTOMER_DEMO.md) to set up and launch
the demo before following this script.

> A parking run can finish without meeting the parking criteria. ADASenv
> Workbench shows what the planner intended, what the simulated vehicle did,
> and where the two diverged. The same run can be replayed and compared without
> relaunching the stack.

## Presenter walkthrough

| Time | Show | Say |
| --- | --- | --- |
| 0:00–0:45 | In **Simulator**, choose **empty perpendicular**, **Slot 0**, and **Hybrid A* Parking Stack**. | “We start with a controlled scene. The map shows the target slot, initial vehicle footprint, and goal pose.” |
| 0:45–2:00 | Choose **4×** pacing, then **Launch simulation**. Point out the plan, driven trail, signed speed and tick counter. Optionally use **Pause view**, then **Follow live**. | “This is an actual C++ stack driving a simulated vehicle. The browser displays the simulator's state. Pausing the view lets us inspect a moment without stopping the run.” |
| 2:00–3:00 | Open **Run Explorer**. Reopen prepared **Run A**, step the replay, then use **Show telemetry charts** and choose **Position** or **Heading**. | “The recording lets another engineer revisit the same decision. Here, execution completed, but the parking criteria were not met before the tick limit. Those are separate outcomes.” |
| 3:00–4:30 | In **Run Explorer**, select prepared **Run A** and **Run B**, then **Compare runs**. Scrub to about **10 s** to show the two paths, then **45–50 s** on the **Goal distance** plot as the runs approach the target. | “The two stacks start from the same scene and pose. One simulated-time cursor drives both recordings. Getting close to the goal is not the same as meeting the parking criteria.” |
| 4:30–5:00 | Leave the paired view open. | “Which of your parking scenarios or regressions would be most useful to inspect side by side?” |

Use the prepared recording from the start if live execution is unavailable or
screen-share time is tight. Say **“This is a recording from an earlier run.”**
If the live run is still in progress when you move to replay, use the prepared
ID rather than opening the active run.

## Presenter setup and rehearsal

1. Follow steps 1–3 of the [demo runbook](RUN_CUSTOMER_DEMO.md). Note the two
   short IDs printed by the preparation helper; the run library may contain
   previous rehearsals.
2. Check both saved runs open, their comparison shows two canvases and paired
   signals, and the live setup is visible at the intended screen-share
   resolution. Keep a second tab open to the prepared comparison for a quick
   fallback.

## What this demo does and does not establish

- **Shows:** live closed-loop simulation, recorded replay, and controlled
  visual comparison of two planner stacks.
- **Does not establish:** production readiness, road safety, benchmark
  superiority, or successful autonomous parking. The default case is a
  reproducible example of diagnosing an episode that did not park in time.
- Keep the API on loopback and share the browser window, not the server. Missing
  telemetry is a dash or a chart gap; this empty scene does not have obstacle
  clearance measurements to compare. Live pace changes presentation speed; it
  is not a performance result.