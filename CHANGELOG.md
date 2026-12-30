# Changelog

## Unreleased

- Fun mode, off unless you switch it on: drivers ahead of you ease off until you catch them, those far ahead twice as
  much, so that you can come back from a crash. Those behind keep the pace of the difficulty. Nobody gets extra speed or
  grip. Races driven with it are left out when the mod judges whether its drivers are quick enough on a course it
  learned, and eased corners are left out of what it learns about a car's grip.
- When the game crashes, the mod writes down what happened and where. At the next start it packs that into one zip and asks
  whether you want to report it, which opens a filled-in form on GitHub in your browser. The mod itself still sends nothing.
- When something goes wrong inside a function the mod has hooked, the game's own error handling gets to deal with it again.
  Before, the game could close although it would have coped.
- Formula GTA leaves the two places in the game alone that VISE hooks as well, and shares others with mods that were there
  first. So both should run, whichever loads first. Before, VISE could not run its scripts properly when Formula GTA was
  first, and Formula GTA did nothing at all when VISE was (#3).

## 1.0.0-rc.1

The first public version, a release candidate for 1.0.

- Opponents in road races drive for themselves, with practised lines on 17 courses. They learn other road courses while you
  race there.
- The game's catch-up can be switched off.
- Four difficulty levels, sliders for pace and aggression, and Verstappen mode.
- Settings window on F12, with a switch that records a race for a problem report. The mod itself sends nothing.
- For game build 1.0.2.1 on VODKA and LMB.
