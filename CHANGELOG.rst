^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^
Changelog for package cuda_blackboard
^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^

0.6.0 (2026-12-21)
------------------
* ci: add bump-new-version and release-new-version-when-merged workflows (`#43 <https://github.com/autowarefoundation/cuda_blackboard/issues/43>`_)
* feat: export the CMake targets of the libraries (`#40 <https://github.com/autowarefoundation/cuda_blackboard/issues/40>`_)
  * feat: export the CMake targets of the libraries
  cuda_blackboard calls autoware_ament_auto_package(EXPORT_LIBRARY_TARGETS) instead of ament_auto_package(). The package now installs a CMake export file, and consumers can link ${cuda_blackboard_TARGETS}. The classic variables stay.
  The macro comes from autoware_cmake, so the package finds autoware_cmake and requires version 1.5.0, the first release with the flag.
  ${CUDA_LIBRARIES} from FindCUDA holds Threads::Threads. The exported target links it, so consumers must find Threads too. Without ament_export_dependencies(Threads), find_package(cuda_blackboard) stops with "the target was not found" in a project that does not find Threads itself.
  * chore: drop the version requirement on autoware_cmake
  The version_gte attribute only reaches the Debian packages that bloom generates for the ROS build farm. rosdep and colcon ignore it, and autoware.repos pins autoware_cmake 1.5.0.
  ---------
* ci(semantic-pull-request): use the pull_request trigger (`#41 <https://github.com/autowarefoundation/cuda_blackboard/issues/41>`_)
  GitHub Actions blocks pull_request_target by default in affected public
  repositories. This applies the change of sync-file-templates PR 113.
* chore: sync files (`#35 <https://github.com/autowarefoundation/cuda_blackboard/issues/35>`_)
  Co-authored-by: github-actions <github-actions@github.com>
* ci(sync-files): follow cppcheck-weekly rename to cppcheck in autoware_universe (`#34 <https://github.com/autowarefoundation/cuda_blackboard/issues/34>`_)
  autoware_universe renamed .github/workflows/cppcheck-weekly.yaml to
  cppcheck.yaml (`autowarefoundation/autoware_universe#12461 <https://github.com/autowarefoundation/autoware_universe/issues/12461>`_), which broke
  the sync-files workflow with "cp: cannot stat". Sync the new file name,
  also sync .cppcheck_macros.cfg which the upstream cppcheck workflows now
  require via --library, and remove the stale cppcheck-weekly.yaml.
  Co-authored-by: Claude Opus 5.5 <noreply@anthropic.com>
* ci(pre-commit): quarterly autoupdate (`#20 <https://github.com/autowarefoundation/cuda_blackboard/issues/20>`_)
  * ci(pre-commit): quarterly autoupdate
  updates:
  - [github.com/pre-commit/pre-commit-hooks: v5.0.0 → v6.0.0](https://github.com/pre-commit/pre-commit-hooks/compare/v5.0.0...v6.0.0)
  - [github.com/igorshubovych/markdownlint-cli: v0.43.0 → v0.49.1](https://github.com/igorshubovych/markdownlint-cli/compare/v0.43.0...v0.49.1)
  - [github.com/adrienverge/yamllint: v1.35.1 → v1.38.0](https://github.com/adrienverge/yamllint/compare/v1.35.1...v1.38.0)
  - [github.com/tier4/pre-commit-hooks-ros: v0.10.0 → v0.10.3](https://github.com/tier4/pre-commit-hooks-ros/compare/v0.10.0...v0.10.3)
  - [github.com/shellcheck-py/shellcheck-py: v0.10.0.1 → v0.11.0.1-1](https://github.com/shellcheck-py/shellcheck-py/compare/v0.10.0.1...v0.11.0.1-1)
  - [github.com/scop/pre-commit-shfmt: v3.10.0-2 → v3.14.1-1](https://github.com/scop/pre-commit-shfmt/compare/v3.10.0-2...v3.14.1-1)
  - [github.com/pycqa/isort: 5.13.2 → 9.0.2](https://github.com/pycqa/isort/compare/5.13.2...9.0.2)
  - https://github.com/psf/black → https://github.com/psf/black-pre-commit-mirror
  - [github.com/psf/black-pre-commit-mirror: 24.10.0 → 26.10.0](https://github.com/psf/black-pre-commit-mirror/compare/24.10.0...26.10.0)
  - [github.com/pre-commit/mirrors-clang-format: v19.1.5 → v23.1.2](https://github.com/pre-commit/mirrors-clang-format/compare/v19.1.5...v23.1.2)
  - [github.com/cpplint/cpplint: 2.0.0 → 2.0.2](https://github.com/cpplint/cpplint/compare/2.0.0...2.0.2)
  - [github.com/python-jsonschema/check-jsonschema: 0.30.0 → 0.38.2](https://github.com/python-jsonschema/check-jsonschema/compare/0.30.0...0.38.2)
  - [github.com/AleksaC/hadolint-py: v2.12.1b3 → v2.15.1](https://github.com/AleksaC/hadolint-py/compare/v2.12.1b3...v2.15.1)
  * style(pre-commit): autofix
  ---------
  Co-authored-by: pre-commit-ci[bot] <66853113+pre-commit-ci[bot]@users.noreply.github.com>
* chore: sync files (`#18 <https://github.com/autowarefoundation/cuda_blackboard/issues/18>`_)
  Co-authored-by: github-actions <github-actions@github.com>
* ci(sync-files): sync codecov.yaml (`#33 <https://github.com/autowarefoundation/cuda_blackboard/issues/33>`_)
  This repository syncs the build-and-test workflow templates, which upload coverage to Codecov, but it has no codecov.yaml. Codecov then posts its default project and patch statuses, which can fail on a small coverage drop. Sync codecov.yaml from sync-file-templates, which makes the statuses informational.
* Contributors: Mete Fatih Cırıt, Ryohsuke Mitsudome, awf-autoware-bot[bot], pre-commit-ci[bot]

0.5.0 (2026-10-27)
-------------------
* Publish the ROS message through Agnocast when Agnocast is enabled (`#27 <https://github.com/autowarefoundation/cuda_blackboard/pull/27>`_)
* Cache the negotiation state so ``publish()`` is safe from any thread, add ``CudaBlackboardAsyncPublisher`` (`#29 <https://github.com/autowarefoundation/cuda_blackboard/pull/29>`_)
* Move GitHub-hosted runners to ubuntu-24.04 (`#28 <https://github.com/autowarefoundation/cuda_blackboard/pull/28>`_)
* Remove spell-check-partial workflow, update flake8-ros (`#31 <https://github.com/autowarefoundation/cuda_blackboard/pull/31>`_)
* Contributors: Jonna Matthiesen, Koichi Imai, Max Schmeller, Mete Fatih Cırıt

0.1.0 (2025-03-17)
-------------------
* Initial release
* Contributors: Kenzo Lobos-Tsunekawa
