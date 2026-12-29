# 📁 Autonomy/Dialog

[⏫ Autonomy](../README.md)

A person says "put the red cube in the box". The robot must understand which action is asked and with which arguments, ask for what is missing, and then act. Here a language model reads the words and fills a form; the C++ checks the values. A tool is a C++ function whose arguments a `Conversation` fills before the call. The conversation has no input nor output of its own: the caller gives the sentences heard and does what each step says (ask, say, call, give up).

![UML class diagram of Autonomy/Dialog: Conversation knows a LanguageModel and the DialogTools and gives one step (Ask, Say, Call or GiveUp); ScriptedLanguageModel derives from LanguageModel and robotik-llm-http implements it; DialogTools owns ToolSpec descriptions; bindGoals adds tools; describe writes what the robot knows.](architecture.svg)

The figure is a UML diagram drawn by [header_diagrams.py](../../../../doc/tools/header_diagrams.py); the colours are explained in [Read the diagrams](../../../../doc/README.md#-read-the-diagrams).

## 📄 Files

| File | What it is for |
|------|----------------|
| [Conversation.hpp](Conversation.hpp) | the dialog with one person, one step at a time |
| [Tools.hpp](Tools.hpp) | `DialogTools`: C++ functions bound as tools, with typed arguments and words for each |
| [DomainTools.hpp](DomainTools.hpp) | makes a tool of each predicate that the domain offers, so a person can ask for a goal |
| [LanguageModel.hpp](LanguageModel.hpp) | the interface of a language model, `LlmSpec`, the providers, `ScriptedLanguageModel` for tests |
| [Describe.hpp](Describe.hpp) | what the robot knows and does, in words, for the model |

## 🧭 Rules

The interface does not know the network. A program chooses its providers with `addLanguageModelProvider`; the hosts add the HTTP models of `extensions/llm-http/` (robotik-llm-http). A plugin never picks the transport. A model can take seconds to answer, so the conversation never waits: `submit` then `poll` at each step.

## 🔗 See also

- [Talking to the robot](../../../../doc/concepts/09-talking-to-the-robot.md)
- [Mission/](../../Mission/README.md)
