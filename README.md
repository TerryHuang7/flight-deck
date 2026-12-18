<p align="center">
  <img src="docs/img/logo.svg" width="88" alt="">
</p>

<h1 align="center">Flight Deck</h1>

<p align="center">
  <b>Check, diagnose, tune and fly a Crazyflie from your browser.</b><br>
  Nothing to install: plug in your Crazyradio and open the page.
</p>

<p align="center">
  <a href="https://terryhuang7.github.io/flight-deck/"><img src="docs/img/open-button.svg" width="340" alt="Open Flight Deck"></a>
</p>

<p align="center">
  <a href="https://terryhuang7.github.io/flight-deck/?demo=brushless&setup=flow">Try the demo, no drone needed</a> ·
  <a href="docs/GUIDE.md">Full guide</a>
</p>

<p align="center">
  <img src="docs/img/overview.png" width="900" alt="Flight Deck: a Crazyflie hovering in the 3D flight-path view, with battery, radio link and flight state">
</p>

## What it does

- **Preflight**: one click checks the radio link, battery, sensors and decks, says what is wrong and how to fix it.
- **Fly**: take off, hover, drive with the keyboard (W A S D) and land. **STOP** (or Space) cuts the motors.
- **Tune**: see and change the controller gains, with the firmware defaults next to them.
- **Review**: replay each flight in 3D, one drone or a whole swarm.

## How to use it

1. Open **[Flight Deck](https://terryhuang7.github.io/flight-deck/)** in **Chrome or Edge** on a computer.
2. Plug in your **Crazyradio** and switch the drone on. The first time only: Windows needs the WinUSB driver
   (Zadig), Linux needs the Bitcraze USB rule; the page's **Help** tab shows how.
3. Type your drone's address, press **Connect**, then run **Preflight**. Fly only when it passes.

No drone at hand? Press **Demo**: everything works on a simulated drone, in any browser.

<p align="center">
  <img src="docs/img/preflight.png" width="900" alt="Preflight: each check with a pass or fail and what to do">
</p>

## Good to know

- Flight is tested on simulated drones; first real flights are under way. Keep people clear and a hand on STOP.
- One person per drone: give each drone its own radio address (cfclient) when several fly in one room.
- Firefox and Safari can run the demo but cannot reach the radio. Aerostack2 and OptiTrack flights need the
  local helper: see the [full guide](docs/GUIDE.md).

<sub>Made for students learning to fly Crazyflies. Not affiliated with Bitcraze.</sub>
