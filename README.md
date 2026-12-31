# VORTEX

**A Rocket League bot built to become an advanced freestyle AI.**

Vortex is an independent Rocket League bot developed in Python using the RLBot v5 framework. Its goal is to combine strong mechanics, smart decision-making and freestyle gameplay.

## Current Features

### Working in-game

- Ground driving and powersliding
- Target-based shooting
- Demo avoidance
- Boost management
- Aerial hits
- Decision-making brain (attack, shadow, save)

### Experimental

- Flips and wavedashes
- Kickoffs for each spawn
- Ground, jump and aerial saves
- Wall play
- Flip aerials
- Double taps
- Ground and wall pinches
- Floor, wall and ceiling recoveries
- Boost feathering

## Project Structure

```text
VortexRLBot/
├── src/
│   ├── bot.py
│   ├── bot.toml
│   ├── loadout.toml
│   ├── controllers/
│   │   ├── aerial_controller.py
│   │   ├── ground_controller.py
│   │   └── recovery_controller.py
│   ├── intelligence/
│   │   ├── arrival.py
│   │   ├── boost_manager.py
│   │   ├── brain.py
│   │   ├── defence.py
│   │   ├── demo_avoidance.py
│   │   ├── shot_selector.py
│   │   └── targeting.py
│   ├── mechanics/
│   │   ├── aerial.py
│   │   ├── double_tap.py
│   │   ├── flip.py
│   │   ├── jump_save.py
│   │   ├── kickoff.py
│   │   ├── pinch.py
│   │   ├── wall_play.py
│   │   └── wavedash.py
│   └── util/
│       ├── ball_prediction_analysis.py
│       ├── boost_pad_tracker.py
│       ├── drive.py
│       ├── orientation.py
│       ├── sequence.py
│       ├── spikes.py
│       └── vec.py
├── rlbot.toml
├── dev.toml
├── run.py
├── run_only.py
├── requirements.txt
└── README.md
```

## Installation

### Requirements

- Rocket League
- Python 3.12 or newer
- Git
- RLBot v5

### Setup

```powershell
git clone https://github.com/AlexSFDev/VortexRLBot.git
cd VortexRLBot
python -m venv venv
.\venv\Scripts\Activate.ps1
python -m pip install --upgrade pip
pip install -r requirements.txt
```

## Running Vortex

```powershell
.\venv\Scripts\Activate.ps1
python run.py
```

To see the on-screen debug text, set `enable_rendering = true` in `rlbot.toml`.

## Roadmap

- [x] 0.1.0: Initial RLBotv5 Foundation.
- [x] 0.1.2: Ground Control, Recovery & Targeting.
- [x] 0.1.3: Flips & Kickoff.
- [x] 0.1.4: Wavedashes.
- [x] 0.1.5: Demo Avoidance.
- [x] 0.1.6: Boost Management
- [x] 0.1.7: Defence & Saves.
- [x] 0.1.8: Aerials.
- [x] 0.1.9: Advanced Shots & Saves.
- [x] 0.2.0: The Brain.
- [x] 0.2.1: Advanced Aerials & Wall Play.
- [x] 0.2.2: Double Taps.
- [x] 0.2.3: Simple Pinches.
- [x] 0.2.4: Advanced Pinches.
- [x] 0.2.5: Recoveries & Air Control.
- [x] 0.2.6: Smarter AI & Decisions.
- [x] 0.2.7: Improved Decision Making.
- [x] 0.2.8: Vortex 0.2.8 - Improved Shooting, Defence, Shot Prediction & Flip Accuracy.
- [x] 0.2.9: Improved Aerial Controlling.
- [ ] 0.3.0: Air dribbling
- [ ] Later: Musty and breezy flicks, ceiling shots, flip resets, psychos

## Developer

**AlexSFDev**

Repository: https://github.com/AlexSFDev/VortexRLBot

## Licence

See [LICENSE](LICENSE).

Vortex is an independent community development project and is not affiliated with Psyonix or Epic Games.
