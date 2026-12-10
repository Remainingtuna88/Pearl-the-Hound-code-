# MentorPi: running the fine-tuned planner on the robot

**Date:** 2026-12-03 · **Owner:** Peter M. Connolly (ISU-ITSA)
**Model:** `plannerft-230m-short-Q8_0.gguf` (LFM2.5-230M, full fine-tune, 4000 examples)
SHA-256 `82b625b27cc7023475c46bf750228d9306d1a0f44f1bde8605008b022e09ba68`

## What this package does

The fine-tuned model was trained on a **short state** and a **short prompt** (from
`planner_ft.py`), not on the robot's old prompts. This package adds a small adapter that
builds exactly that input from the robot's situation and sends it to the model.

| File | Where it goes | What it is |
|---|---|---|
| `mentorpi/planner/planner_ft.py` | new | Your training file. Only `goal_name()` and `goal_status()` were changed, as its own notes allow: the robot calls the fields `action` and `state`. |
| `mentorpi/planner/ft_planner_client.py` | new | The adapter. It sends the model the exact training input and checks the answer with the same checker as before. |
| `mentorpi/app.py` | **replaces** the robot's copy (backed up first) | Adds the `ft` choice next to `rules` and `llm`. Nothing else changed. |
| `tests/test_ft_planner.py` | new | Checks for the adapter. |

- **`config.py` is not touched.** You choose the planner per run with `MENTORPI_PLANNER=ft`.
- **Without it, nothing changes.** The RulePlanner stays the default.
- **No battery reading on this robot:** the adapter tells the model 100% ("not low"), which is how
  the RulePlanner already treats an unknown battery.

**Checked (in the cloud copy of the robot's code):**
- 106 tests pass (98 before plus 8 new).
- In **50,000 random robot situations**, the answer the model was trained to give on the
  adapter's short state equals the robot's RulePlanner decision every time (0 mismatches, all 8
  kinds of decision covered).
- Your 240 test states: `rules()` and your Colab answers both match the expected answer, 240/240.
- The real model was **not** run here; your Colab test covers that.

## Install (flash drive, same method as before)

1. **Laptop:** put **`mentorpi_ft_planner.zip`** and **`plannerft-230m-short-Q8_0.gguf`** (from your
   `mentorpi_planner_ft` zip) on the flash drive. **Eject it properly.**
2. **File Manager on the Pi:** copy **`mentorpi_ft_planner.zip`** into **Home Folder**, and
   **`plannerft-230m-short-Q8_0.gguf`** into **Home Folder → `models`** (`/home/pi/models`). Then eject
   the drive.
3. **Pi terminal (not Docker)**, one line at a time:
   ```
   cd ~ && rm -rf ~/ft_tmp && unzip -o mentorpi_ft_planner.zip -d ~/ft_tmp
   ```
   ```
   cp ~/docker/tmp/mentorpi_backend/mentorpi/app.py ~/app_before_ft.py
   ```
   ```
   cp ~/ft_tmp/mentorpi_ft_planner/mentorpi/app.py ~/docker/tmp/mentorpi_backend/mentorpi/
   ```
   ```
   cp ~/ft_tmp/mentorpi_ft_planner/mentorpi/planner/planner_ft.py ~/ft_tmp/mentorpi_ft_planner/mentorpi/planner/ft_planner_client.py ~/docker/tmp/mentorpi_backend/mentorpi/planner/
   ```
   ```
   cp ~/ft_tmp/mentorpi_ft_planner/tests/test_ft_planner.py ~/docker/tmp/mentorpi_backend/tests/
   ```
   The `cp` lines print nothing when they work. The second line is the backup.
4. **Make sure the model copied cleanly** (10 seconds; a flash-drive copy damaged a model before):
   ```
   sha256sum ~/models/plannerft-230m-short-Q8_0.gguf
   ```
   ✅ It must start with **`82b625b2`**. If not, copy the file again.

## Run it

Follow the turn-only demo manual as usual. **Only two commands change:**

**Step 1 (start the models, Pi terminal, not Docker):** add `PLANNER_GGUF=...` at the front:
```
cd ~/mentorpi_backend && PLANNER_GGUF=$HOME/models/plannerft-230m-short-Q8_0.gguf VLM_MMPROJ=$HOME/models/mmproj-LFM2.5-VL-450m-Q8_0.gguf nohup bash scripts/start_models.sh > /tmp/models.log 2>&1 &
```
Do this from a fresh start. If the models are already running with the old planner, restart the
Pi first, because stopping one model server by hand can easily stop the vision model too.

**Step 9 (start the robot software, inside Docker):** add `MENTORPI_PLANNER=ft` at the front:
```
MENTORPI_PLANNER=ft MENTORPI_TURN_ONLY=1 MENTORPI_STUB=0 python3 run.py > /tmp/backend.log 2>&1 &
```

**Is it on?**
```
curl -s localhost:8081/health
grep "planner.backend" /tmp/backend.log
```
✅ `{"status":"ok"}`, and a line with `backend=ft`. The dashboard's **Planner model** health now
really checks the model server.

**Is it deciding?** After SET TARGET:
```
grep "planner.decision" /tmp/backend.log | tail -3
```
✅ `ok=True prompt_version=ft-short latency_ms=...`. The `latency_ms` value is how long each
decision takes on the Pi (Colab CPU: about 1.9 s on average).

## Things to know

- **It's the same decisions, made by the AI.** The model learned the RulePlanner's rules, so the
  car should behave the same as before, just with an AI model deciding.
- **It costs CPU.** Before, the planner server sat idle. Now it answers every 2 seconds on 1 core,
  next to the vision model (already about 5 s per look). If the car gets noticeably slower, or
  `latency_ms` is often over about 5000, switch back (below).
- **If the planner server is down or slow,** the robot never acts on a broken answer. It falls back
  to holding still (3 s), and only when nothing else is running.
- Works in **turn-only** mode (above) and in normal no-map mode (drop `MENTORPI_TURN_ONLY=1`; the car
  will then drive).

## Switch back to the RulePlanner (no reinstall)

Start step 9 **without** `MENTORPI_PLANNER=ft` (or with `MENTORPI_PLANNER=rules`). To undo the
install completely:
```
cp ~/app_before_ft.py ~/docker/tmp/mentorpi_backend/mentorpi/app.py
```
