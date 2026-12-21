# SoftGpsReceiver software overview

SoftGpsReceiver is a software GNSS receiver written in C++17 with Qt 6. It turns raw radio samples into satellite
measurements and a position, and shows every step on the way: the raw signal, acquisition, tracking loops, bit
synchronisation, navigation messages, ephemerides, satellite orbits, pseudoranges and the position solution. It handles
GPS L1 C/A, Galileo E1 and GLONASS L1OF, from recordings (IF or I/Q sample files) or live from a radio: a USRP (UHD), a
HackRF One, a Signal Hound SM200, a GPSSim TCP stream, or a recording replayed at its real rate.

This document is for a reviewer. It shows how the program is put together and how control and data flow through it,
from `main()` down to the signal processing. Every function, class and data structure is described in the reference
documentation generated from the code comments, which also draws a call graph and a caller graph for every function.

| Document | Where | What it covers |
|---|---|---|
| This overview | `docs/overview/overview.md`, also the main page of the reference | structure, flow graphs, threads, reading order |
| Reference documentation | `docs/reference/html/index.html` (generated, kept in git; *Help > Code reference* in the program) | every file, class, function and field, with call graphs |
| How the receiver works | `docs/help/how-it-works.html` | the signal processing and the ICD references |
| README | `README.md` | building, drivers, radios, recordings, results |

## 1. Programs and modules

![Programs and modules](architecture.svg)

| Directory | Built as | Contents |
|---|---|---|
| `src/core/` | static library `gnsscore` (Qt Core, Concurrent, Network) | everything that does not need a window: sample input, codes, acquisition, tracking, navigation decoding, orbits, positioning, the batch pipeline `Receiver` and the real-time `LiveEngine` |
| `src/gui/` | part of `SoftGpsReceiver` | `MainWindow`, the thirteen tab pages (each a `PageBase` with a Qt Designer form), `PlotWidget`, `SkyPlotWidget`, `GlobeWidget` (the earth and satellites in 3-D), `PopOutWindow` (a plot in a window of its own), `DataTable`, `SettingsDialog`, and the look of it all: `Theme` (light and dark), `ThemeStyle`, `icons` |
| `src/main.cpp` | `SoftGpsReceiver` | the GUI program's `main()` |
| `src/cli/` | `gnss_cli` | the command-line program |
| `tests/` | test programs (option `GNSS_BUILD_TESTS`) | unit and GUI tests, recording generators, stand-in radio drivers |

The core is organised in layers, each using only those below it:

| Layer | Files | Namespace or class |
|---|---|---|
| Orchestration | `Receiver`, `LiveEngine`, `CoreReservation`, `Settings` | `gnss::Receiver`, `gnss::LiveEngine`, `gnss::ReceiverSettings` |
| Position | `Pvt`, `Ephemeris`, `Geodesy` | `gnss::pvt`, `gnss::orbit`, `gnss::geo` |
| Navigation data | `NavMessage` (GPS LNAV), `GalileoNav` (I/NAV), `GlonassNav` | `gnss::nav`, `gnss::inav`, `gnss::glo` |
| Tracking | `Tracking` | `gnss::Tracking`, `gnss::ChannelTracker` |
| Acquisition | `Acquisition` | `gnss::Acquisition` |
| Signal | `Fft`, `CaCode`, `GalileoCodes`, `GlonassCode`, `SignalAnalysis`, `MathUtil`, `Constants` | `gnss::analysis` and free functions |
| Input | `SignalSource`, `LiveRing`, `LiveInput` and its radios, `BandSplitter` | `gnss::SignalSource`, `gnss::LiveInput` |

## 2. The GUI program: main()

![main() and the MainWindow constructor](gui_main.svg)

`main()` (`src/main.cpp`) creates the `QApplication`, sets the organisation and application names that `QSettings`
uses, sets the style (`ThemeStyle`, based on Fusion) and reads its arguments. Normally it shows the `MainWindow`, opens a recording
(`MainWindow::openInitialFile`: the one named on the command line, else the last one used, else a large `.bin` file
near the program) and enters Qt's event loop. With `--screenshots <dir>` it instead processes the recording (or runs live
for `--live <seconds>`), saves a picture of every page and sub-tab, and exits.

The `MainWindow` constructor builds the forms, puts every tab page in a scroll area of its own, gives every page the
`Receiver` whose results it shows, connects every action and signal, and restores the settings, the theme, the window
geometry and the dock layout. From then on everything happens in answer to an event.

`MainWindow::chooseTheme()` applies the light or the dark theme (*View > Theme*): `Theme::choose()` sets the program's
palette, and the window takes the theme's style sheet, which its dialogs and pop-out windows inherit. Pages give their
plots and tables the colours of the light theme; `PlotWidget`, `SkyPlotWidget` and `DataTable` convert them as they draw
(`Theme::mark()`, `Theme::cell()`), so nothing is computed again when the theme changes.

## 3. MainWindow: actions, the worker thread and live snapshots

![MainWindow event flow](mainwindow_events.svg)

The GUI thread owns the window, the pages and the `Receiver`'s results once they are published. Long work runs
elsewhere:

- **Processing a recording.** `startRun()` decides which stages must be redone, then starts a worker `QThread` that
  calls `Receiver::runAcquisition`, `runTracking`, `runNavigation` or `runPvt`. Each of these first runs the stages it
  lacks. The worker reports through queued signals: `progressChanged` (progress bars), `stageCompleted` (the pages of
  that stage may now read its results and are refreshed) and `logMessage`. `QThread::finished` ends the run. Stop sets
  the `Receiver`'s cancel flag, which acquisition and tracking poll.
- **Live mode.** `startLive()` starts the `LiveEngine` (section 5). Its pipeline thread publishes a snapshot once per
  update period and signals `snapshotReady`; `onLiveSnapshot()` takes the snapshot, hands it to the `Receiver`
  (`applyLiveSnapshot`) so that every page reads it like batch results, and redraws only the page on screen. While a
  live run updates the pages their plots are locked (`PageBase::setPlotsLocked()`), unless the user freezes them; what
  the pages show, such as the satellite and the time, can always be chosen, and a plot opened in its own window.
- **Replay.** A live run on the open recording can be paused and moved, which a radio cannot. Its panel above the
  tabs is a player: `setReplayPaused()` passes Play and Pause to `LiveEngine::setPaused`, and `onPositionChosen()` the
  position chosen with the slider to `LiveEngine::seek`. Paused, the plots are unlocked and the engine sends snapshots
  only when something changed; `showReplayStatus()` moves the slider with each one.

The readable stage (`readableStage()`, `setReadableStage()` in `GuiUtil`) is the rule that keeps the threads apart: a
page reads a stage's results only once that stage is complete, and a run first lowers the readable stage below the
stages it is about to recompute, so the worker only writes results that no page is reading.

## 4. The batch pipeline: Receiver

![The four stages of the batch pipeline](batch_pipeline.svg)

| Stage | Function | Reads | Produces (member of `Receiver`) | Shown on |
|---|---|---|---|---|
| 1 Acquire | `runAcquisition()` -> `Acquisition::run()` | samples | `acq`: per satellite, acquired or not, code phase, Doppler, C/N0 | Acquisition, Overview |
| 2 Track | `runTracking()` -> `Tracking::trackChannel()` per satellite, in parallel | samples, `acq` | `trk`: per channel and code period, correlator outputs, loop states, C/N0, lock | Tracking |
| 3 Decode | `runNavigation()` -> `nav::decodeChannel()` per channel, `nav::collectGlobal()` | `trk` | `nav`: bits, subframes, pages and words, ephemeris; `gnav`: almanacs, health, ionosphere, UTC | Bit sync, Navigation message, Ephemeris |
| 4 Solve | `runPvt()` -> `pvt::solve()` | `trk`, `nav`, `gnav` | `pvt`: per epoch, observations, position, clock, velocity, DOP; statistics | Satellites, Pseudoranges, Position, Globe, Overview |

The Raw signal, C/A codes, Overview and Live pages do not wait for a stage (their `stage()` is 0).

## 5. The live receiver: LiveEngine

![LiveEngine threads](live_threads.svg)

| Thread | Priority | Runs | Owns or shares |
|---|---|---|---|
| Input (one or more, per radio) | the driver's | `LiveInput` subclass: receives samples | writes `LiveRing` |
| Acquisition | low | `acquisitionLoop()`: searches for satellites without a channel, with `Acquisition::run()` on Qt's global pool | writes `newlyAcquired_`, `acqBySat_` under `acqMutex_` |
| Pipeline | high | `pipeline()`: adopts acquisitions as channels, advances every channel to the newest sample (thread pool `pool_`), and once per update period decodes, solves and publishes; pauses and moves a replay (`steerReplay()`) | owns the channels; writes `latest_` under `snapMutex_` |
| Recorder (optional) | normal | `recorderLoop()`: writes the samples to an int16 I/Q file | reads `LiveRing` |
| GUI (or the CLI's main thread) | normal | `takeSnapshot()`, `stop()` | reads `latest_` under `snapMutex_` |

While a live run is going, `CoreReservation` keeps every thread but the GUI's off one processor (Windows CPU Sets), so
the window stays responsive however busy the receiver is. Processing a recording uses every processor.

**Pausing and moving a replay.** `ReplayInput` only decides how much of the recording is visible, so pausing it is
enough to stop the receiver: no more samples arrive. Moving it takes the channels along, which the pipeline thread
owns, so `LiveEngine::seek()` leaves a request that the pipeline carries out between two passes (`moveTo()`), in the
way that keeps most of what the receiver knows:

| Move | What happens | Function |
|---|---|---|
| forwards by up to 60 s | the visible limit moves, and the channels track on to it in slices of half a second, with snapshots in between | `ReplayInput::seek()` |
| backwards, where every channel still holds 36 s of history before the new place | each channel returns to the loop state it kept nearest before it (`ChannelTracker::State`, one every half second) and tracks the rest again, to the same values as the first time; channels that started later go, and channels dropped since come back | `rewindTo()` |
| anywhere else | every channel is dropped, and the next round of searches looks 36 s before the new place, from where the new channels track up to it | `restartAt()` |

In every case the ephemeris cache and the position solutions before the new place are kept (`pvt::LiveSolver::moveTo()`),
and a search under way is cancelled and its results dropped, as it looked at the old place (`redirectSearches()`).

## 6. The command-line program: gnss_cli

![gnss_cli main()](cli_main.svg)

`gnss_cli` runs the same `Receiver` and `LiveEngine` without a window. Given a recording it runs the four stages in turn
and prints the results of each; with `--live` or a radio option it runs the `LiveEngine` and prints one status line per
update. Its exit code says which stage failed (2 to 7).

## 7. Tests

| Program | Tests |
|---|---|
| `test_tracking` | carrier tracking through a jump of the receiver's oscillator; the names given to live recordings |
| `test_galileo` | the Galileo I/NAV decoder, against the worked example in Annex D.2 of the Galileo OS SIS ICD, and the code tables |
| `test_glonass` | GLONASS search and tracking on a simulated signal, string encoding, Hamming check and decoding, orbit integration |
| `test_replay` | a replayed recording paused and moved forwards and backwards, on a made-up signal: the channels taken back hold exactly what they held the first time |
| `test_gui` | the real widgets (offscreen), with the player of a replayed recording on a made-up signal; given a recording, also processing, live replay and closing |
| `gen_glonass`, `add_galileo` | generate recordings with simulated GLONASS or Galileo satellites |
| `fake_uhd`, `fake_sm` | stand-in driver DLLs, to test the USRP and SM200 paths without a radio |

## 8. Function-level flow graphs

Every function in the reference documentation has a **call graph** (the functions it calls) and a **caller graph** (the
functions that call it), drawn by Doxygen with Graphviz. Start from `main()` in `main.cpp` and follow the graphs down.
Every program has a `main()` of its own, so the reference names the others after their program to keep their call
graphs apart: `main_gnss_cli()` for the command-line program, `main_test_gui()`, `main_test_tracking()` and so on for
the tests (the source files are unchanged; see `docs/doxygen_filter.py`). The file pages also show which headers each
file includes and is included by.

## 9. Suggested reading order

1. `src/main.cpp`, then `src/gui/MainWindow.h` and `MainWindow.cpp`: how the program starts and reacts.
2. `src/core/Settings.h`: every parameter, with units.
3. `src/core/Receiver.h` and `Receiver.cpp`: the pipeline and its results.
4. One stage at a time: `Acquisition`, `Tracking`, `NavMessage` (then `GalileoNav`, `GlonassNav`), `Ephemeris`,
   `Geodesy`, `Pvt`.
5. `src/core/LiveEngine.h` and `LiveEngine.cpp`, with `LiveInput.h` and `LiveRing`: the real-time receiver.
6. The pages in `src/gui/`, each next to its `.ui` form.

## 10. Rebuilding this documentation

- Reference documentation: `cmake --build <build dir> --target docs`, or run `doxygen docs/Doxyfile` in the project
  folder. Needs Doxygen and Graphviz. The result is `docs/reference/html/index.html`; it is kept in git, so rebuild
  and commit it after changing the code.
- The flow graphs on this page: edit the `.dot` files in `docs/overview/` and run `docs/overview/render.cmd`, which
  writes the `.svg` files next to them.
