# Contributing to ReBox3d

ReBox3d is open source under the [MIT License](LICENSE). Please read this
document before opening a pull request.

## Before you start

1. Open an issue or discussion describing the problem or change. Wait for a
   maintainer response before writing substantial code.
2. Keep each change scoped to one logical topic.
3. Link the issue in the pull request with `Closes #123`.

## Pull requests

1. Fork the repository and create a branch from `main`.
2. Make small, focused commits.
3. Ensure the full test suite and CI pass.
4. Fill out the pull request template.

## Coding conventions

- Library code is C17. Samples use C++20.
- Follow the existing style and run `clang-format` before committing.
- Public APIs need Doxygen comments. Comment non-obvious code.

## Tests

Add integration or end-to-end coverage for behavior changes. Avoid tests that
only restate implementation details.

## LLM policy

Follow the LLM usage note in [README.md](README.md). All contributions are
reviewed by the maintainer.

## Questions

Open a [Discussion](../../discussions).
