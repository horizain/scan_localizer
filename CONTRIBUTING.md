Any contribution that you make to this repository will
be under the Apache 2 License, as dictated by that
[license](http://www.apache.org/licenses/LICENSE-2.0.html):

~~~
5. Submission of Contributions. Unless You explicitly state otherwise,
   any Contribution intentionally submitted for inclusion in the Work
   by You to the Licensor shall be under the terms and conditions of
   this License, without any additional terms or conditions.
   Notwithstanding the above, nothing herein shall supersede or modify
   the terms of any separate license agreement you may have executed
   with Licensor regarding such Contributions.
~~~

## 代码风格与推送前 Lint 检查

本仓库的 C++ 代码风格由根目录 `.clang-format`（Google/ROS 2 风格、2 空格缩进、100 列行宽）定义，并在 ROS 2 CI 中运行 `ament_cpplint`、`ament_flake8`、`ament_pep257`、`ament_lint_cmake`、`ament_copyright` 与 `ament_xmllint`（已排除对 C++20 续行缩进过度敏感的 `ament_cmake_uncrustify`）。

推送 PR 前，建议在 WSL2 / ROS 2 Jazzy 环境下执行本地一键检查：

```bash
# 仅执行本机已安装的 ament lint 检查
./tools/check_lint.sh

# 使用 .clang-format 格式化已修改的 C++ 文件，再执行 lint 检查
./tools/check_lint.sh --format
```

如需在每次 `git commit` 时自动检查，可安装可选的 pre-commit 钩子：

```bash
pre-commit install
```
