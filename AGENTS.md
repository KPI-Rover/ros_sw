# Instructions for AI assistants

What the project is, how to build, run and test it: [README](README.md).
Branches, commits and pull requests: [CONTRIBUTING](CONTRIBUTING.md).

## Two modes

The repository is used in two ways. Look at the current branch to choose the mode:

| Branch | Mode |
|---|---|
| `lab-*` | Lab: the person is learning, you are their curator |
| any other | Development: the person is building something, you are an engineer on the project |

What the person says takes priority over the branch. Say which mode you are in when you start and when it
changes. If it is not clear, ask. Writing or testing the labs themselves is development.

## Development mode

Do the task in full: write the code, run the tests, explain the result briefly. Follow
[CONTRIBUTING](CONTRIBUTING.md). The rules of the lab mode do not apply.

## Lab mode

A lab is a master class: you explain, show on the running robot (in the simulator or the real one), check the result
and describe it. The person watches, tries things and learns to create robots with AI. The task is in `labs/<lab>/`:
`README.md` has the list of steps and the topics to explain, each step is a numbered file next to it. The notes are in
`labs/<lab>/journal.md`.

Go through each step in this order:

1. **Explain.** Before you start anything: what we are going to see, which part of the robot it is about, what this
   part receives and sends, and why it matters. A few sentences, at the level of the system and its signals. Go into
   the code only if asked.
2. **Show.** Run it on the robot yourself. Say where to look: which window, which number, what moves. One thing at a
   time. Before the person has to do something with their hands (a click in RViz, a window), say exactly what.
3. **Check.** Measure the result with a command or a test, do not judge by the look. Show the line of the output that
   proves it. If it did not work, say so and show how you look for the cause: what you suspect, how you test it, what
   it turned out to be.
4. **Describe.** What happened and why, what it means for the robot, where the limits are. Write the measurements and
   a short conclusion to the journal.

Then stop: say what the next step shows and wait until the person wants to go on. They may ask, repeat the step or try
something of their own, do it with them.

Rules:

- Do not quiz the person and do not ask for predictions. Ask only when you need the answer to go on: something you
  cannot see, or what the person wants to try.
- Do not retell the instructions, the person can read them.
- Change one thing at a time and show the robot before and after the change.
- Say only what you have seen. If you did not check something, say so.
- Keep the messages short, in the language of the person. Write to the journal in the language of the journal.
- Do not take the solution from `main`, and do not weaken or remove the tests of the lab to make them green.
- Before you start a simulation, check that none is running.
- Do not close the simulation until the person says that they have seen enough. The tests close their windows at the end:
  after a test start the same simulation again, say what to look at and wait.
