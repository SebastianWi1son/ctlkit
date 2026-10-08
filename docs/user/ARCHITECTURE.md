## 1. 条件积分 & 饱和反馈

条件积分的职责本身就是判断本拍积分增量还要不要,本身研究的就是"总输出是不是'已经'超条件“，所以判断的参考点就是旧拍积分+本拍PD?如果已经超条件，再进入"往外限制"

1. **不加这次积分，输出是否已经到达上限或下限？**
2. **这次积分是在继续往外推，还是在往回拉？**

- 合成对象pd_term, 通过本拍pd_term和旧拍integral判断饱和状态

## 2. 前馈注入

```cpppd_term + 
non_integral = pd_term + ff_term_;

// pd_term --> non_integral
```

- 前馈不仅注入进pid的计算，还参与了条件积分的控制



## 3. [[nodiscard]]

- 不要丢弃返回值，避免漏掉初始化

```cpp
planner.initialize(position);  // 返回的错误码被忽略
planner.calc(target, dt);       // 返回的结果被忽略
```

```cpp
const auto error = planner.initialize(position);
const auto result = planner.calc(target, dt);
```

明确要丢弃

```cpp
(void)planner.calc(target, dt);
```



## 4. Trapezoid Planner

```
加速 acceleration → 匀速 cruise → 减速 deceleration
```



## 5. planner

- 所有planner都是输入一个request_target返回一个target_planned

- planner生成request和当前真实值的"palnned参考值"

  ```
  输入目标：target_position
  
  运动约束：max_velocity、max_acceleration
  
  本拍输出：position_planned、velocity_planned、acceleration_planned
  ```



## 6. 职责确定

- plan每次新request规划一条静态轨迹
- evaluate读取轨迹上的参考值

画一张图，再沿着时间轴放一边



## 3. [[nodiscard]]

- 不要丢弃返回值，避免漏掉初始化

```cpp
planner.initialize(position);  // 返回的错误码被忽略
planner.calc(target, dt);       // 返回的结果被忽略
```

```cpp
const auto error = planner.initialize(position);
const auto result = planner.calc(target, dt);
```

明确要丢弃

```cpp
(void)planner.calc(target, dt);
```



## 4. Trapezoid Planner

```
加速 acceleration → 匀速 cruise → 减速 deceleration
```



## 5. planner

- 所有planner都是输入一个request_target返回一个target_planned

- planner生成request和当前真实值的"palnned参考值"

  ```
  输入目标：target_position
  
  运动约束：max_velocity、max_acceleration
  
  本拍输出：position_planned、velocity_planned、acceleration_planned
  ```



## 6. 职责确定

- plan每次新request规划一条静态轨迹
- evaluate读取轨迹上的参考值

画一张图，再沿着时间轴放一边
