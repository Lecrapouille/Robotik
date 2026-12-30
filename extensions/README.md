# 🧩 Extensions

[⏫ Project README](../README.md)

Some parts need a library that most robots do not want: a network client, a Prolog engine. They are not in the four libraries. Two of them implement an interface of `robotik-autonomy`, and a program that wants one registers it at its start. The third one is headers that a plugin includes.

![UML package diagram of extensions: a program registers llm-http and prolog; llm-http implements LanguageModel with cpp-httplib, prolog implements InferenceEngine with SWI-Prolog.](architecture.svg)

The figure is a UML diagram drawn by [header_diagrams.py](../doc/tools/header_diagrams.py); the colours are explained in [Read the diagrams](../doc/README.md#-read-the-diagrams).

## 📄 Folders

| Folder | Library | What it adds | Needs |
|--------|---------|--------------|-------|
| `llm-http/` | `robotik-llm-http` | language models over HTTP: OpenAI, Ollama, llama.cpp, vLLM, Claude ([HttpLanguageModels.hpp](llm-http/HttpLanguageModels.hpp)) | OpenSSL |
| `onnx/` | `robotik-onnx` (headers) | neural networks in ONNX files: the YOLOX detector, the inputs of a camera network, what a learned controller needs ([README](onnx/README.md)) | ONNX Runtime, downloaded by the build when a plugin asks for it |
| `prolog/` | `robotik-prolog` | rules in Prolog for the planner and the role of a robot: `rules: x.pl` ([PrologRules.hpp](prolog/PrologRules.hpp)) | SWI-Prolog |

Without SWI-Prolog on the computer, `robotik-prolog` is not built and the rest builds the same. The web page has none of them. `robotik-onnx` is for Linux only today.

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

`robotik-onnx` is the contrary: the plugin asks for it, in its `.mk`, and nothing is registered.

```make
$(eval $(ROBOTIK_ONNX))
robotik_my_robot.DEPENDS := robotik-onnx onnxruntime
```

```cpp
#include "onnx/YoloxDetector.hpp"

p_simulation.mission().perception("robot.head_camera")
    .add<robotik::onnx::YoloxDetector>(model, kinds);
```

## 🔗 See also

- [Talking to the robot](../doc/concepts/09-talking-to-the-robot.md)
- [The PDDL planner](../doc/concepts/08-pddl-planner.md): the rules of a domain
- [Which piece for which job](../doc/concepts/14-which-piece-for-which-job.md)
