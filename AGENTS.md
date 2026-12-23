# AGENTS.md

本仓库对 coding agent 的通用约束。规则逐条追加。

## 代码风格

1. 总是显式写 `this->` 访问成员，不使用隐式成员访问。

   ```cpp
   // 对
   this->state = State::Running;
   this->mutex.lock();

   // 错
   state = State::Running;
   mutex.lock();
   ```

   适用对象是非静态数据成员和成员函数。静态成员仍写 `ClassName::member`。
