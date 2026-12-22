# 📁 Simulation/Story

[⏫ Simulation](../README.md)

A reception robot must be tested with people who walk in, wait and talk. A story plays them. A condition starts an event, which then runs its actions: walk to a place, say a sentence, wait, play a clip. The actors are part of what the world does by itself; no skill controls them. A `Story` plays on a `StoryWorld`: the simulated mission gives its own world, and another program can give a bridge to another simulator.

![UML class diagram of Simulation/Story: Story owns a StorySpec read from x.story.yaml and plays on a StoryWorld interface; StorySpec owns StoryEvent items that own StoryAction items; storyQueries uses the Story; the SimulatedMission gives its world.](architecture.svg)

The figure is a UML diagram drawn by [header_diagrams.py](../../../../doc/tools/header_diagrams.py); the colours are explained in [Read the diagrams](../../../../doc/README.md#-read-the-diagrams).

## 📄 Files

| File | What it is for |
|------|----------------|
| [StorySpec.hpp](StorySpec.hpp) | plain data: events, actions, places, variables |
| [Story.hpp](Story.hpp) | plays the events in simulation time |
| [StoryWorld.hpp](StoryWorld.hpp) | what the story needs from its world: time, poses, place and animate an actor, show speech |
| [StoryQueries.hpp](StoryQueries.hpp) | conditions about the story: `(said visitor hello)`, `(at visitor desk)`, `(story_var x)` |

## 🧭 Rules

The mission steps the story with the world, before the scenario logic. The robot hears an actor through its microphone and sees it through its sensors, never through the story.

## 🔗 See also

- [Story file](../../../../doc/reference/07-story-file.md)
- [Perceiving people](../../../../doc/concepts/10-perceiving-people.md)
