# 🧩 Extensions

[⏫ Project README](../README.md)

Some parts need a library that most robots do not want: a network client, a Prolog engine. They are not in the four libraries. Each one is a small library that implements an interface of `robotik-autonomy`, and a program that wants it registers it at its start.

![UML package diagram of extensions: a program registers llm-http and prolog; llm-http implements LanguageModel with cpp-httplib, prolog implements InferenceEngine with SWI-Prolog.](architecture.svg)

The figure is a UML diagram drawn by [header_diagrams.py](../doc/tools/header_diagrams.py); the colours are explained in [Read the diagrams](../doc/README.md#-read-the-diagrams).

## 📄 Folders

| Folder | Library | What it adds | Needs |
|--------|---------|--------------|-------|
| `llm-http/` | `robotik-llm-http` | language models over HTTP: OpenAI, Ollama, llama.cpp, vLLM, Claude ([HttpLanguageModels.hpp](llm-http/HttpLanguageModels.hpp)) | OpenSSL |
| `prolog/` | `robotik-prolog` | rules in Prolog for the planner and the role of a robot: `rules: x.pl` ([PrologRules.hpp](prolog/PrologRules.hpp)) | SWI-Prolog |

Without SWI-Prolog on the computer, `robotik-prolog` is not built and the rest builds the same. The web page has neither of them.

## 🔌 Use one

```cpp
int main()
{
    robotik::addHttpLanguageModels(); // before the first mission opens
    robotik::addPrologRules();
    ...
}
```

`robotik-sim`, `robotik-run` and the [C interface](../bindings/c/README.md) register them already. A plugin must not: the program owns them, and a plugin may be unloaded.

## 🔗 See also

- [Talking to the robot](../doc/concepts/09-talking-to-the-robot.md)
- [The PDDL planner](../doc/concepts/08-pddl-planner.md): the rules of a domain
- [Which piece for which job](../doc/concepts/14-which-piece-for-which-job.md)
