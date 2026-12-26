// SPDX-License-Identifier: GPL-3.0-or-later OR LicenseRef-RobotIK-Commercial
// Copyright (c) 2020-2026 Quentin Quadrat
//
// This file is part of RobotIK. It is available under the GNU GPL v3 or,
// for users who cannot use the GPL, under a commercial license.
// See LICENSING.md for details.

#include "PrologRules.hpp"
#include "PrologProgram.hpp"

#include "RobotIK/Autonomy/Planning/InferenceEngine.hpp"

#include <SWI-Prolog.h>

#include <atomic>
#include <condition_variable>
#include <functional>
#include <future>
#include <mutex>
#include <optional>
#include <string>
#include <thread>
#include <utility>
#include <vector>

namespace robotik
{

// ****************************************************************************
//! Frees every term made since its construction (after Prologot, the
//! SWI-Prolog extension of Godot by the same author). A term made inside is
//! gone with it: never return one.
// ****************************************************************************
class Frame
{
public:

    // -----------------------------------------------------------------------------
    Frame() : m_frame(PL_open_foreign_frame()) {}
    // -----------------------------------------------------------------------------
    ~Frame()
    {
        PL_discard_foreign_frame(m_frame);
    }
    Frame(Frame const&) = delete;
    Frame& operator=(Frame const&) = delete;

private:

    fid_t m_frame;
};

// -----------------------------------------------------------------------------
static term_t atomTerm(std::string const& p_text)
{
    term_t const term = PL_new_term_ref();
    (void)PL_put_atom_nchars(term, p_text.size(), p_text.data());
    return term;
}

// -----------------------------------------------------------------------------
static term_t compound(char const* p_name, std::vector<term_t> const& p_args)
{
    term_t const args = PL_new_term_refs(p_args.size());
    for (std::size_t i = 0U; i < p_args.size(); ++i)
    {
        (void)PL_put_term(args + i, p_args[i]);
    }
    term_t const term = PL_new_term_ref();
    functor_t const functor =
        PL_new_functor_sz(PL_new_atom(p_name), p_args.size());
    (void)PL_cons_functor_v(term, functor, args);
    return term;
}

// -----------------------------------------------------------------------------
//! A list of what @p p_make gives for each item, in order.
template <class Items, class Make>
static term_t listTerm(Items const& p_items, Make&& p_make)
{
    term_t const list = PL_new_term_ref();
    (void)PL_put_nil(list);
    for (auto item = p_items.rbegin(); item != p_items.rend(); ++item)
    {
        (void)PL_cons_list(list, p_make(*item), list);
    }
    return list;
}

// -----------------------------------------------------------------------------
static std::string textOf(term_t p_term)
{
    char* text = nullptr;
    std::size_t length = 0U;
    if (PL_get_nchars(p_term,
                      &length,
                      &text,
                      CVT_ATOM | CVT_STRING | CVT_NUMBER | CVT_WRITE |
                          REP_UTF8 | BUF_DISCARDABLE) == 0)
    {
        return "?";
    }
    return { text, length };
}

// -----------------------------------------------------------------------------
//! Calls @p p_visit with each item of a list.
template <class Visit>
static void forEachItem(term_t p_list, Visit&& p_visit)
{
    term_t const rest = PL_copy_term_ref(p_list);
    term_t const item = PL_new_term_ref();
    while (PL_get_list(rest, item, rest) != 0)
    {
        p_visit(item);
    }
}

// -----------------------------------------------------------------------------
static term_t argument(term_t p_term, std::size_t p_index)
{
    term_t const result = PL_new_term_ref();
    (void)PL_get_arg_sz(p_index, p_term, result);
    return result;
}

// -----------------------------------------------------------------------------
//! Calls a predicate of PROLOG_PROGRAM; its last argument is the answer.
//! @return The value inside ok(Value), or the text of error(Text).
static Result<term_t> ask(char const* p_name, std::vector<term_t> p_args)
{
    p_args.push_back(PL_new_term_ref());
    term_t const args = PL_new_term_refs(p_args.size());
    for (std::size_t i = 0U; i < p_args.size(); ++i)
    {
        (void)PL_put_term(args + i, p_args[i]);
    }
    int const done = PL_call_predicate(
        nullptr,
        PL_Q_NODEBUG | PL_Q_CATCH_EXCEPTION,
        PL_predicate(p_name, static_cast<int>(p_args.size()), "robotik_rules"),
        args);
    term_t const answer = args + p_args.size() - 1U;
    if (done == 0)
    {
        return failure("rules: SWI-Prolog failed in " + std::string(p_name));
    }
    if (PL_is_functor(answer, PL_new_functor_sz(PL_new_atom("ok"), 1)) != 0)
    {
        return argument(answer, 1U);
    }
    return failure("rules: " + textOf(argument(answer, 1U)));
}

// -----------------------------------------------------------------------------
//! Starts SWI-Prolog, once for the program, on a thread that never ends: its
//! first thread is special, and the one of a mission may stop.
//! @return Why it does not start, or empty.
static std::string const& startProlog()
{
    static std::string const s_error = []
    {
        std::promise<std::string> started;
        std::future<std::string> result = started.get_future();
        std::thread(
            [promise = std::move(started)]() mutable
            {
                static char s_name[] = "robotik";
                static char s_quiet[] = "--quiet";
                static char s_signals[] = "--no-signals";
                static char s_init[] = "-f";
                static char s_none[] = "none";
                static char s_packs[] = "--no-packs";
                static char* s_args[] = { s_name, s_quiet, s_signals, s_init,
                                          s_none, s_packs, nullptr };
                std::string error;
                if (PL_is_initialised(nullptr, nullptr) == 0 &&
                    PL_initialise(6, s_args) == 0)
                {
                    promise.set_value("SWI-Prolog does not start: is "
                                      "SWI_HOME_DIR right?");
                    return;
                }
                {
                    Frame const frame;
                    term_t const goal = PL_new_term_ref();
                    term_t const program = PL_new_term_ref();
                    (void)PL_put_string_chars(program, PROLOG_PROGRAM);
                    if (PL_chars_to_term(
                            "[P]>>setup_call_cleanup(open_string(P, S), "
                            "load_files(user:robotik_rules, [stream(S), "
                            "silent(true)]), close(S))",
                            goal) == 0)
                    {
                        error = "SWI-Prolog: no library(yall)";
                    }
                    else
                    {
                        term_t const args = PL_new_term_refs(2);
                        (void)PL_put_term(args, goal);
                        (void)PL_put_term(args + 1, program);
                        if (PL_call_predicate(nullptr,
                                              PL_Q_NODEBUG | PL_Q_NORMAL,
                                              PL_predicate("call", 2, "user"),
                                              args) == 0)
                        {
                            error = "SWI-Prolog does not read the engine";
                        }
                    }
                }
                promise.set_value(std::move(error));
                // Sleeps until the program ends.
                std::mutex mutex;
                std::unique_lock<std::mutex> lock(mutex);
                std::condition_variable never;
                never.wait(lock, [] { return false; });
            })
            .detach();
        return result.get();
    }();
    return s_error;
}

// ****************************************************************************
//! The rules of one mission: a module of SWI-Prolog, and the thread that uses
//! it. The tables of SWI-Prolog belong to a thread, so one thread does all,
//! whichever thread runs the mission.
// ****************************************************************************
class PrologRules final: public InferenceEngine
{
public:

    PrologRules() = default;
    ~PrologRules() override;
    PrologRules(PrologRules const&) = delete;
    PrologRules& operator=(PrologRules const&) = delete;

    Result<void> load(std::vector<std::filesystem::path> const& p_files,
                      std::vector<PredicateName> const& p_given) override;
    // -----------------------------------------------------------------------------
    std::vector<PredicateName> getDefined() const override
    {
        return m_defined;
    }
    Result<void> setFacts(std::span<ObservedAtom const> p_facts) override;
    Result<std::vector<ObservedAtom>>
    solve(PredicateName const& p_predicate) override;

private:

    //! Runs @p p_work on the thread of the rules and waits for its end.
    void run(std::function<void()> const& p_work);
    //! The thread: one work after the other.
    void serve();

    std::string const m_module = "robotik_rules_" + std::to_string(++s_count);
    std::vector<PredicateName> m_defined;          //!< See @ref getDefined.
    std::mutex m_mutex;                            //!< Of the two next ones.
    std::condition_variable m_changed;             //!< Work given, or done.
    std::function<void()> const* m_work = nullptr; //!< To do, or null.
    bool m_stop = false;                           //!< The thread ends.
    std::thread m_thread;                          //!< See @ref serve.
    static inline std::atomic<unsigned> s_count{ 0U }; //!< Modules made.
};

// -----------------------------------------------------------------------------
PrologRules::~PrologRules()
{
    if (!m_thread.joinable())
    {
        return;
    }
    run(
        [this]
        {
            Frame const frame;
            term_t const module = atomTerm(m_module);
            (void)PL_call_predicate(
                nullptr,
                PL_Q_NODEBUG | PL_Q_CATCH_EXCEPTION,
                PL_predicate("rules_drop", 1, "robotik_rules"),
                module);
        });
    {
        std::lock_guard<std::mutex> const lock(m_mutex);
        m_stop = true;
    }
    m_changed.notify_all();
    m_thread.join();
}

// -----------------------------------------------------------------------------
void PrologRules::run(std::function<void()> const& p_work)
{
    std::unique_lock<std::mutex> lock(m_mutex);
    m_work = &p_work;
    m_changed.notify_all();
    m_changed.wait(lock, [this] { return m_work == nullptr; });
}

// -----------------------------------------------------------------------------
void PrologRules::serve()
{
    (void)PL_thread_attach_engine(nullptr);
    std::unique_lock<std::mutex> lock(m_mutex);
    for (;;)
    {
        m_changed.wait(lock, [this] { return m_work != nullptr || m_stop; });
        if (m_stop)
        {
            break;
        }
        (*m_work)();
        m_work = nullptr;
        m_changed.notify_all();
    }
    (void)PL_thread_destroy_engine();
}

// -----------------------------------------------------------------------------
Result<void>
PrologRules::load(std::vector<std::filesystem::path> const& p_files,
                  std::vector<PredicateName> const& p_given)
{
    if (std::string const& error = startProlog(); !error.empty())
    {
        return failure("rules: " + error);
    }
    if (!m_thread.joinable())
    {
        m_thread = std::thread([this] { serve(); });
    }
    Result<void> result = success();
    run(
        [&]
        {
            Frame const frame;
            term_t const files =
                listTerm(p_files,
                         [](std::filesystem::path const& p_file)
                         { return atomTerm(p_file.string()); });
            term_t const given = listTerm(
                p_given,
                [](PredicateName const& p_name)
                {
                    term_t const arity = PL_new_term_ref();
                    (void)PL_put_int64(arity,
                                       static_cast<std::int64_t>(p_name.arity));
                    return compound("/", { atomTerm(p_name.name), arity });
                });
            Result<term_t> const defined =
                ask("rules_load", { atomTerm(m_module), files, given });
            if (!defined)
            {
                result = failure(defined.error());
                return;
            }
            forEachItem(defined.value(),
                        [this](term_t p_item)
                        {
                            std::int64_t arity = 0;
                            (void)PL_get_int64(argument(p_item, 2U), &arity);
                            m_defined.push_back(
                                { textOf(argument(p_item, 1U)),
                                  static_cast<std::size_t>(arity) });
                        });
        });
    return result;
}

// -----------------------------------------------------------------------------
Result<void> PrologRules::setFacts(std::span<ObservedAtom const> p_facts)
{
    Result<void> result = success();
    run(
        [&]
        {
            Frame const frame;
            term_t const facts = listTerm(
                p_facts,
                [](ObservedAtom const& p_fact)
                {
                    std::vector<term_t> args;
                    for (std::string const& arg : p_fact.first.args)
                    {
                        args.push_back(atomTerm(arg));
                    }
                    term_t const atom =
                        args.empty()
                            ? atomTerm(p_fact.first.predicate)
                            : compound(p_fact.first.predicate.c_str(), args);
                    return compound(
                        "fact", { atom, atomTerm(toString(p_fact.second)) });
                });
            if (Result<term_t> const done =
                    ask("rules_facts", { atomTerm(m_module), facts });
                !done)
            {
                result = failure(done.error());
            }
        });
    return result;
}

// -----------------------------------------------------------------------------
Result<std::vector<ObservedAtom>>
PrologRules::solve(PredicateName const& p_predicate)
{
    std::vector<ObservedAtom> atoms;
    std::string error;
    run(
        [&]
        {
            Frame const frame;
            term_t const arity = PL_new_term_ref();
            term_t const limit = PL_new_term_ref();
            (void)PL_put_int64(arity,
                               static_cast<std::int64_t>(p_predicate.arity));
            (void)PL_put_int64(limit, PROLOG_MAX_STEPS);
            Result<term_t> const answers = ask("rules_solve",
                                               { atomTerm(m_module),
                                                 atomTerm(p_predicate.name),
                                                 arity,
                                                 limit });
            if (!answers)
            {
                error = answers.error();
                return;
            }
            forEachItem(
                answers.value(),
                [&](term_t p_item)
                {
                    Frame const inside;
                    Atom atom{ p_predicate.name, {} };
                    forEachItem(argument(p_item, 1U),
                                [&atom](term_t p_arg)
                                { atom.args.push_back(textOf(p_arg)); });
                    atoms.emplace_back(std::move(atom),
                                       textOf(argument(p_item, 2U)) == "true"
                                           ? Truth::True
                                           : Truth::Unknown);
                });
        });
    if (!error.empty())
    {
        return failure(error);
    }
    return atoms;
}

// -----------------------------------------------------------------------------
void addPrologRules()
{
    static std::once_flag s_once;
    std::call_once(s_once,
                   []
                   {
                       addInferenceEngine(
                           ".pl",
                           [] { return std::make_unique<PrologRules>(); });
                   });
}

} // namespace robotik
