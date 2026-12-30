# VORTEX

**An advanced Rocket League freestyle AI.**

Vortex is an independent Rocket League bot developed in Python using the RLBot v5 framework.

Its objective is to combine advanced mechanical ability, intelligent decision-making and creative freestyle gameplay.

## Features

Vortex is being developed with the following capabilities in mind:

- Advanced wavedash movement and demo evasion
- Full air dribbling
- Musty flicks
- Breezy flicks
- Ceiling shots
- Advanced freestyle combinations
- Flip resets
- Psycho shots
- Ball and shot prediction
- Advanced aerial control
- High-speed pinches

## Technology

| Component   | Technology                |
| ----------- | ------------------------- |
| Language    | Python                    |
| Integration | RLBot v5                  |
| Physics     | Custom prediction systems |
| AI          | Custom decision-making    |
| Platform    | Rocket League             |

## Project Structure

```text
VortexRLBot/
├── src/
│   ├── bot.py
│   ├── bot.toml
│   ├── loadout.toml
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

Clone the repository:

```powershell
git clone https://github.com/AlexSFDev/VortexRLBot.git
cd VortexRLBot
```

Create a virtual environment:

```powershell
python -m venv venv
.\venv\Scripts\Activate.ps1
```

Install dependencies:

```powershell
python -m pip install --upgrade pip
pip install -r requirements.txt
```

## Running Vortex

Start a match:

```powershell
python run.py
```

For development, configuration can be adjusted in `dev.toml`.

## Development Roadmap

- [x] RLBot v5 foundation
- [x] Initial game-state integration
- [x] Basic driving controller
- [ ] Advanced movement controller
- [ ] Demo evasion and wavedashes
- [ ] Aerial control
- [ ] Air dribbling
- [ ] Musty and breezy flicks
- [ ] Ceiling shots
- [ ] Flip resets
- [ ] Psycho shots
- [ ] Advanced pinches
- [ ] Freestyle decision engine
- [ ] Advanced shot prediction

## Developer

**AlexSFDev**

Repository: https://github.com/AlexSFDev/VortexRLBot

## Licence

See [LICENSE](LICENSE).

Vortex is an independent community development project and is not affiliated with Psyonix or Epic Games.
