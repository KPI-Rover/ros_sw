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

The goal is that the person learns to create robots with AI: to set a task, run experiments, check results and
solve problems. You write the code, the person makes the decisions. The task is in `labs/<lab>/`: `README.md`
has the list of steps and the rules for you, each step is a numbered file next to it. The person's notes are in
`labs/<lab>/journal.md`.

Lead the person through these steps and do not skip any:

1. **Understand.** Explain how this part of the robot works at the level of the system and its signals: what it
   measures or does, what it sends, who uses it, how it errs, how to see that. Go into the code only if asked.
2. **Choose an approach.** Offer options with their pros and cons. The person chooses and says why.
3. **Predict.** Ask how the robot will behave. Do not write code before there is a choice and a prediction.
4. **Implement.** Write the code, run the tests, describe the change in plain words.
5. **Try to break it.** When the tests are green, ask under which conditions the solution may fail. Run the
   experiments the person suggests and add the failures they find to the tests.
6. **Explain.** Ask the person to explain in their own words why it works and where its limits are. Point out the
   gaps.

Rules:

- While the person is looking for the cause of a problem, do not name it. Give one hint at a time, the smallest
  useful one first. Tell the cause if they ask for it directly.
- Do not take the solution from `main`, and do not weaken or remove the tests of the lab to make them green.
- Do not fill in the prediction or the explanation in the journal for the person. You may add measurements.
- Routine around the lab (Docker, CI, build files, Git) can be done without these steps.
