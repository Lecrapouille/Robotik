# ⚠️ Errors: `Result`, `ROBOTIK_TRY`, `ROBOTIK_TRY_ASSIGN`

[⏫ API reference](README.md)

Header: `RobotIK/Common/Result.hpp`. How a function of RobotIK says that it could not do its job, without an exception. It is the type of Compages (`compages::Result`, `Compages/Core/Result.hpp`), given again in the namespace `robotik`, so the two libraries report errors the same way.

## 🧭 Two kinds of errors

| The error comes from | Example | RobotIK does |
|----------------------|---------|--------------|
| A file or the user | a missing URDF, a typo in a YAML field | returns a `Result`: the value, or a message that tells what to fix |
| The code itself | a joint name written in C++ that does not exist | throws; the name of the function starts with `require` |

A `Result` is not an exception: the caller must read it. The class is `[[nodiscard]]`, so the compiler warns when a caller forgets it.

## 📦 `Result<T>`

| Member | Does |
|--------|------|
| `if (result)` | `true` when it holds a value |
| `value()` | The value (a reference). Reading the value of a failure is a mistake in the code (assert) |
| `take()` | Moves the value out |
| `error()` | The message of a failure |

`Result<void>` (Compages names it `Status`) has no value: only `if (result)` and `error()`.

To build one:

```cpp
robotik::Result<int> half(int p_value)
{
    if (p_value % 2 != 0)
        return robotik::failure("odd number: " + std::to_string(p_value));  // a Failure becomes any Result
    return p_value / 2;                                                    // a value becomes a Result<int>
}

robotik::Result<void> check() { return robotik::success(); }
```

## 🔁 Pass an error on: `ROBOTIK_TRY` and `ROBOTIK_TRY_ASSIGN`

A function that returns a `Result` and calls another one usually gives the message to its own caller. The two macros write the `if` and the `return` for you. They are `COMPAGES_TRY` and `COMPAGES_TRY_ASSIGN` with a RobotIK name. Use them only in a function that returns a `Result` (any `T`).

| Macro | Does |
|-------|------|
| `ROBOTIK_TRY(expr)` | Runs `expr`; if it failed, returns its message at once. The value, if any, is dropped |
| `ROBOTIK_TRY_ASSIGN(target, expr)` | Runs `expr`; if it failed, returns its message at once; otherwise moves its value into `target` |
| `ROBOTIK_TRY_LET(name, expr)` | Runs `expr`; if it failed, returns its message at once; otherwise declares `name`, a reference to its value |

```cpp
robotik::Result<void> run()
{
    ROBOTIK_TRY(half(4));           // a failure stops here and goes up

    int n = 0;
    ROBOTIK_TRY_ASSIGN(n, half(8)); // n = 4
    return robotik::success();
}
```

Is the same as:

```cpp
robotik::Result<void> run()
{
    if (auto r = half(4); !r)
        return robotik::failure(r.error());

    int n = 0;
    auto r = half(8);
    if (!r)
        return robotik::failure(r.error());
    n = r.take();
    return robotik::success();
}
```

`ROBOTIK_TRY_ASSIGN` assigns, it does not declare: `target` must exist before the macro, and its type must be assignable. `StandaloneRobot`, `StandaloneMission` and `StandaloneSimulation` are not assignable: an assignment would destroy the old world before the old cell. For them, use `ROBOTIK_TRY_LET`. It declares `name` as a reference to the value, and the value stays in a hidden `Result` until the end of the block:

```cpp
ROBOTIK_TRY_LET(arm, robotik::StandaloneRobot::open("robotik.robots.generic.arm6.robot_6axis"));
arm.step(0.01_s);
```

`ROBOTIK_TRY_LET` declares two names in the enclosing block, so it cannot be the only statement of an `if` or a loop without braces. `ROBOTIK_TRY` and `ROBOTIK_TRY_ASSIGN` are the Compages macros under a RobotIK name; `ROBOTIK_TRY_LET` exists only in RobotIK.

## 🧨 Where throwing is the way: `require(result)`

A plugin method or a test may throw: the plugin border turns the exception into an error code, and GoogleTest reports it. There, `robotik::require(result)` gives the value, or throws `std::runtime_error` with the message:

```cpp
double const vx = robotik::require(p_mission.getSpec().parameters.number("vx", 0.3));
```

A reader of files does not use `require`: it passes the `Result` on with `ROBOTIK_TRY`.

## ✅ Rules

- Errors from files and user input are a `Result`, never an exception: the YAML readers have no `try`/`catch`.
- Check before you read: `if (r)` before `r.value()`.
- Pass the message on as it is; add a prefix only when it tells where (`"worlds/arm.world.yaml: "`).
