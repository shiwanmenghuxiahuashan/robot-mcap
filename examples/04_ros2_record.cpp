/// @file
/// @brief 用户故事：把 /example/int 录成 rosbag2 能直接读取的会话。
/// @details 作为现场的机器人运维工程师，我要把这个话题录成 ros2bag 能直接读取的会话，
///          以便事后用 ros2 bag info 检查、用 ros2 bag play 复现故障。
///
///          这个故事分三幕：
///            准备：告诉插件录哪些话题，把配置、诊断、计数登记成宿主服务。
///            录制：启动录制，自己发五条消息，确认一条不少地进了录制器。
///            收尾：停止录制，补写 rosbag2 读取会话目录所需的 metadata.yaml。
///
///          中途要等两件不同的事。第一件是发布者看见订阅，说明 DDS 配对完成。
///          第二件是录制器收齐五条，说明数据真的落了地。两件事发生的时间不同，
///          分开等，超时报错才说得清卡在哪一步。
///
///          示例自带发布者，不用另开终端。构建和 ros2 bag info 验证命令见 examples/README.md。

/// @note 先把要用的声明拿进来。项目头用双引号，ROS 2 和标准库头用尖括号，
///       搜索路径由构建系统提供。
#include <chrono>
#include <filesystem>
#include <iostream>
#include <memory>
#include <rclcpp/rclcpp.hpp>
#include <std_msgs/msg/int32.hpp>
#include <stdexcept>
#include <string>
#include <system_error>
#include <thread>

#include "robot_mcap/plugin_runtime.hpp"
#include "robot_mcap/recorder.hpp"
#include "robot_mcap/recording_flow.hpp"
#include "ros2_adapter.hpp"

/// @note 下面这些辅助东西只给这个文件用。匿名 namespace 让它们不外泄，
///       也不跟别的编译单元撞名。
namespace {

    /// @note :: 限定名字所在的作用域。你要写 20ms 这种自定义字面量，得让编译器在
    ///       std::chrono_literals 里找到它，20ms 等价于 std::chrono::milliseconds{20}。
    ///       后面的 using 声明每次只引入一个名字，之后写 IRos2SourceConfig 就够了，
    ///       不必写全 robot_mcap::ros2::IRos2SourceConfig。
    using namespace std::chrono_literals;
    using robot_mcap::ros2::IRos2Diagnostics;
    using robot_mcap::ros2::IRos2SourceConfig;
    using robot_mcap::ros2::IRos2SourceStats;
    using robot_mcap::ros2::Ros2DiagnosticsLog;
    using robot_mcap::ros2::Ros2MetadataWriter;
    using robot_mcap::ros2::Ros2Qos;
    using robot_mcap::ros2::Ros2SourceOptions;
    using robot_mcap::ros2::Ros2SourceStats;

    /// @note 第一幕的第一件事：把话题配置交给插件。
    ///
    ///       这里有个绕不开的限制。ros2_source 是单独编译的 .so，它编译时还不认识你写的
    ///       任何类，所以两边先约定一个接口 IRos2SourceConfig，插件那边只会调 options()。
    ///       你要做的就是写个类实现它，把配置递过去。这就是"依赖倒置"落到实处的样子：
    ///       插件依赖抽象的接口，你依赖同一个接口，谁也不认识谁的具体实现。
    ///
    ///       ConfigHolder 自己持有一份配置，保证 options() 返回的引用在插件整个生命周期里
    ///       都有效，不会指向一个已经被销毁的临时对象。
    ///       public 继承让宿主能把 ConfigHolder 当成 IRos2SourceConfig 交出去，final 到此为止。
    class ConfigHolder final : public IRos2SourceConfig {
       public:
        /// @note 这个对象必须显式构造，explicit 就是为这件事服务的。
        ///       不加的话，哪天你随手写 ConfigHolder h = options; 编译器会悄悄复制一份 options
        ///       造个新对象。那行看起来像赋值，其实是构造，还白搭一次拷贝。
        ///       加上之后你必须明写 ConfigHolder{options}，代码里一眼就能看出在造东西。
        ///       冒号后面是成员初始化列表，直接用参数构造 options_。std::move 把参数转成
        ///       可移动的表达式，由 options_ 的移动构造函数接手。
        ///       调用处传的是左值，所以参数会先复制一份，原来的 options 仍然可用。
        ///       你后面还要拿它写 metadata.yaml，别提前搬空了。
        explicit ConfigHolder(Ros2SourceOptions options) : options_(std::move(options)) {
        }

        /// @note 插件只想读配置，不想复制整个话题列表，所以返回 const 引用。
        ///       参数列表后的 const 表示它可以通过 const 对象调用。
        ///       override 让编译器核对它确实覆盖了接口的虚函数。签名写错会直接报错，
        ///       而不是悄悄多出一个没人调用的新函数。
        const Ros2SourceOptions& options() const override {
            return options_;
        }

       private:
        /// @note private 把成员锁在类内。插件只能通过 options() 拿到只读视图，改不了你的配置。
        ///       options_ 按值存放，跟 ConfigHolder 一起构造，一起销毁。
        Ros2SourceOptions options_;
    };

    /// @note 录制流程每一步都可能失败。比起一层层返回错误码，你更希望出错就停下并立刻报出
    ///       原文。这里把失败的 Status 转成异常，main() 就能在一个地方打印原因、设置退出码。
    ///       const Status& 是借用，不复制路径和错误详情。
    void check(const robot_mcap::Status& status) {
        if (!status.ok()) {
            /// @note path.string() 取出 std::string，+ 把几段文字拼起来。
            ///       throw 构造 std::runtime_error 并抛出，控制流转到能接住它的 catch。
            throw std::runtime_error(
                status.operation + " " + status.path.string() + ": " + status.detail
            );
        }
    }

    /// @note 停止录制时可能一边报主错误一边还有清理错误。你希望一次看全，
    ///       而不是修好一个又冒出一个，所以两条都拼进同一条消息。
    void check_stop(const robot_mcap::RuntimeStopResult& stopped) {
        if (stopped.ok()) {
            /// @note void 函数里的 return; 立即结束，成功时跳过下面的拼接。
            return;
        }
        std::string detail = stopped.error.operation + ": " + stopped.error.detail;
        /// @note 范围 for 依次访问清理阶段收集到的错误。const 引用直接读元素，不复制。
        for (const robot_mcap::Status& error : stopped.cleanup_errors) {
            /// @note += 把右边拼好的文字追加到 detail 末尾。
            detail += "; " + error.operation + ": " + error.detail;
        }
        throw std::runtime_error("runtime stop failed: " + detail);
    }

    /// @note ROS 2 的订阅匹配和消息接收都在后台线程发生。你既不想写死一个 sleep 然后祈祷
    ///       时间够了，也不想条件永远不成立时一直挂着。于是每 20ms 看一次条件，
    ///       同时用单调时钟划一道上限。
    ///       template <typename Predicate> 把条件的类型交给编译器从实参推导。
    ///       两处传入的 lambda 各有自己的类型，wait_for 都用 predicate() 来检查。
    template <typename Predicate>
    bool wait_for(Predicate predicate, std::chrono::milliseconds timeout) {
        /// @note 返回 true 表示等到了，false 表示超时。predicate 按值传入，
        ///       这个局部对象保存本次的 lambda。
        ///       auto 推导出 steady_clock 的时间点类型，当前时间加等待时长就是截止时刻。
        ///       sleep_for 只暂停调用 wait_for 的线程，ROS 2 的发现和回调照常在后台跑。
        const auto deadline = std::chrono::steady_clock::now() + timeout;
        /// @note 每轮进循环前先调用 predicate()，再用 ! 判断条件是否还没成立。
        ///       >= 比较两个时间点。一旦超时就 return false，后面的 sleep_for 不再执行。
        while (!predicate()) {
            if (std::chrono::steady_clock::now() >= deadline) {
                return false;
            }
            std::this_thread::sleep_for(20ms);
        }
        return true;
    }

    /// @note 按时间顺序走完整场：准备输出目录、装配配置和运行时、启动录制、发消息确认收齐、
    ///       停止并写 metadata。两个路径参数都以 const 引用传入，函数只是借用它们。
    int run_example(const std::filesystem::path& root, const std::filesystem::path& module_path) {
        /// @note 准备输出目录。path 为 / 提供了重载，这里把 04-ros2 拼到 root 下面。
        const std::filesystem::path parent = root / "04-ros2";
        /// @note Recorder::start() 要求会话目录由它独占创建，所以重跑前先删掉上一次的录制。
        ///       带 error_code 参数的 remove_all 把文件系统错误写进 ignored，不抛异常；
        ///       接下来的 create_directories 用抛异常的重载，建不出目录就交给 main() 报错。
        ///       ignored 是普通局部对象，remove_all 的形参是 std::error_code&，
        ///       所以直接传 ignored，传 &ignored 会得到指针类型，编译不过。
        std::error_code ignored;
        std::filesystem::remove_all(parent / "session", ignored);
        std::filesystem::create_directories(parent);

        /// @note 你只录一个话题。push_back 的花括号按 Ros2TopicOption 的成员顺序依次初始化
        ///       话题名、消息类型、required、allow_late 和 QoS。
        ///       required=true 且 allow_late=false 的意思是：启动前的预检必须看得见
        ///       /example/int 且类型匹配。发布者没起来或类型写错，启动直接失败。
        ///       这个失败正是你想要的，总比录出一个空文件强。
        ///       Ros2Qos{} 用默认值，深度 10、reliable、volatile，能和示例发布者配上。
        Ros2SourceOptions options;
        /// @note 两个 . 依次访问 options 的 topics 成员并调用它的 push_back，
        ///       把这条配置放到列表末尾。
        options.topics.push_back({"/example/int", "std_msgs/msg/Int32", true, false, Ros2Qos{}});

        /// @note 现在把三样东西交给插件。make_shared 一次做两件事：在堆上造一个对象，
        ///       再用 shared_ptr 包住它返回。auto 让左边不用重复写类型名。
        ///       写成 std::shared_ptr<ConfigHolder> config 也完全一样，只是长一点。
        ///       shared_ptr 可以复制很多份指向同一个对象，最后一份销毁时才真正删除。
        ///       所以宿主和插件拿着同一份对象：插件往 stats 里加计数，你在这里直接读得到。
        ///       要是按值传，插件改的是它自己的副本，你这边永远是 0。
        auto config      = std::make_shared<ConfigHolder>(options);
        auto diagnostics = std::make_shared<Ros2DiagnosticsLog>();
        auto stats       = std::make_shared<Ros2SourceStats>();

        /// @note 装配链和 03 一样。 RecordingFlow 管预检和启停，CoreRecordingSink 把这些调用
        ///       以及插件提交的消息转给 Recorder。两处都用同一个 parent，
        ///       预检检查的就是实际写文件的目录。
        robot_mcap::RecorderOptions recorder_options;
        /// @note 先默认构造，再用 . 访问成员、用 = 赋值。
        recorder_options.parent_directory = parent;
        recorder_options.session_id       = "session";
        auto recorder = std::make_shared<robot_mcap::Recorder>(recorder_options);
        auto sink     = std::make_shared<robot_mcap::CoreRecordingSink>(recorder);
        /// @note StartContext{parent, 0} 用花括号传预检参数。parent 是要检查的目录，
        ///       0 表示示例不设最低可用空间阈值。
        auto flow =
            std::make_shared<robot_mcap::RecordingFlow>(robot_mcap::StartContext{parent, 0});

        /// @note 插件启动时会按名字来要服务，名字必须和插件里 require_service 写的字符串一致，
        ///       运行时就是靠字符串查表的。
        ///       插件从 config 读话题配置，往 diagnostics 写发现或订阅问题，
        ///       你通过 stats 确认录制器到底收了多少条。
        ///       bind_host_service<IRos2SourceConfig> 的模板参数指定登记的接口类型。
        ///       shared_ptr<ConfigHolder> 能转成 shared_ptr<IRos2SourceConfig>，
        ///       两份指针仍共享同一个 ConfigHolder 的所有权。
        ///       check(...) 先求出内层调用返回的 Status，再以 const 引用交给 check；
        ///       这个临时 Status 在整条语句结束前一直有效。
        robot_mcap::PluginRuntime runtime;
        check(runtime.bind_host_service<robot_mcap::IRecordingSink>(sink, "IRecordingSink"));
        check(runtime.bind_host_service<IRos2SourceConfig>(config, "IRos2SourceConfig"));
        check(runtime.bind_host_service<IRos2Diagnostics>(diagnostics, "IRos2Diagnostics"));
        check(runtime.bind_host_service<IRos2SourceStats>(stats, "IRos2SourceStats"));
        /// @note recording_flow_factory(flow) 返回一个工厂函数。add_plugin_factory 只是把它存起来，
        ///       等 start() 真要创建插件实例时才调用。
        check(
            runtime.add_plugin_factory("recording_flow", robot_mcap::recording_flow_factory(flow))
        );
        /// @note 这一行把 ros2_source 的 .so 读进来，登记它导出的工厂。
        check(runtime.load_plugin_module(module_path));

        /// @note 发布者必须先建好，required 话题的预检才看得见它。
        ///       Node::make_shared 是类的静态成员，可以用类名加 :: 直接调用。
        ///       -> 通过智能指针访问节点。create_publisher<Int32> 的模板参数决定发布者
        ///       接收哪种消息，后面 publish(message) 因此能在编译期检查消息类型。
        ///       rclcpp::QoS(10) 构造临时 QoS 对象，.reliable() 在它上面设置可靠性。
        auto publisher_node = rclcpp::Node::make_shared("example_publisher");
        auto publisher      = publisher_node->create_publisher<std_msgs::msg::Int32>(
            "/example/int",
            rclcpp::QoS(10).reliable()
        );

        /// @note ros2_source 在 apply() 里登记话题预检。所有插件完成 apply() 后，
        ///       运行时按依赖先激活 recording_flow，让它跑预检并启动 Recorder，
        ///       再激活 ros2_source，让它建立订阅、起处理回调的线程。
        ///       start() 的花括号构造一份临时 vector<string>，指定本次启用哪些插件。
        check(runtime.start({"ros2_source", "recording_flow"}));

        /// @note 预检只确认话题存在。订阅和发布者真正在 DDS 里配上还要一点时间，
        ///       所以发第一条消息之前，先等发布者看到订阅匹配。
        ///       [&] 是默认按引用捕获，这个 lambda 实际只用到 publisher。
        ///       把 lambda 先存成局部变量再传进去也一样：
        ///         auto matched = [&publisher]() -> bool {
        ///           return publisher->get_subscription_count() > 0;
        ///         };
        ///         if (!wait_for(matched, 5000ms)) { /* 处理超时 */ }
        ///       原写法省略了空参数列表 () 和返回类型 -> bool，编译器从 return 推导。
        ///       wait_for 每轮都重新查询匹配数量。超时时它返回 false，外面的 ! 变成 true，
        ///       于是执行 if 里的 throw。
        if (!wait_for([&] { return publisher->get_subscription_count() > 0; }, 5000ms)) {
            throw std::runtime_error("recording subscription did not match the publisher");
        }

        /// @note 每轮构造一条局部的 Int32 消息，10ms 只是个发送节奏，不用太在意。
        ///       for 的三部分依次是初始化、循环条件、更新。value 从 1 开始，每轮之前检查
        ///       value <= 5，每轮之后执行 ++value。value 只在循环内可见。
        for (int value = 1; value <= 5; ++value) {
            std_msgs::msg::Int32 message;
            /// @note message 是对象，用 . 访问字段；publisher 是智能指针，用 -> 调它的方法。
            message.data = value;
            publisher->publish(message);
            std::this_thread::sleep_for(10ms);
        }
        /// @note publish() 返回不代表消息已经进了录制器，它可能还躺在 DDS 队列里。
        ///       插件的订阅回调把 CDR 字节交给 Recorder，submit_copy 成功之后才累加 stats。
        ///       所以你要等计数变成 5，才说明五条都真的落地。
        ///       超时的时候把实际计数打进异常，你自己跑一眼就知道是丢消息还是根本没启动。
        ///       两个 lambda 都按引用捕获外层变量，wait_for 返回前就完成检查，
        ///       那时这些局部变量都还有效。
        ///       == 只比较计数和 5，结果是 bool；上面给 message.data 赋值用的是 =。
        if (!wait_for([&] { return stats->count("/example/int") == 5; }, 5000ms)) {
            /// @note std::to_string 把整数转成 std::string，再用 + 拼进异常消息。
            throw std::runtime_error(
                "recorder received " + std::to_string(stats->count("/example/int")) +
                " of 5 messages"
            );
        }

        /// @note 运行时先让 ROS 2 停止投递新回调，再等正在执行的回调结束。
        ///       随后 RecordingFlow 停止 Recorder，排空写入队列，发布最终的会话清单。
        check_stop(runtime.stop());
        /// @note stop 是 std::optional<StopResult>，录制器真的给出结果时才有值。
        ///       || 从左到右短路求值：has_value() 为 false 时左边已经成立，
        ///       右边的 stop->ok() 会被跳过，不会解引用空的 optional。
        ///       第一个 -> 取 shared_ptr 指向的 RecordingFlow，result() 返回结果对象，
        ///       用 . 取它的 stop 成员，第二个 -> 取 optional 里的 StopResult。
        ///       展开看就是三步：
        ///         bool failed = !flow->result().stop.has_value();
        ///         if (!failed) { failed = !flow->result().stop->ok(); }
        ///         if (failed) { /* 抛出下面的异常 */ }
        if (!flow->result().stop.has_value() || !flow->result().stop->ok()) {
            throw std::runtime_error("recording flow did not stop cleanly");
        }

        /// @note metadata.yaml 里的消息数来自已完成的 MCAP，所以必须等核心收尾之后才写。
        ///       Ros2MetadataWriter 读最终清单和 MCAP，写出 ros2 bag info 和 ros2 bag play
        ///       要用的 metadata.yaml，同时把回放准备状态和 ROS 2 诊断记进 manifest.json。
        const std::filesystem::path session = parent / "session";
        Ros2MetadataWriter          writer;
        /// @note *diagnostics 解引用 shared_ptr，把现有诊断对象以 const 引用交给 write()，
        ///       不复制整个列表。下面的 diagnostics->snapshot() 也可以写成
        ///       (*diagnostics).snapshot()。
        check(writer.write(session, options, *diagnostics));

        /// @note 收尾把结果打出来，你自己跑的时候才知道到底成没成。
        ///       << 是输出流的运算符重载，每次写入都返回同一个流，
        ///       所以一条语句能接着输出文字、数字和换行。
        std::cout << "recorded " << stats->count("/example/int") << " messages on /example/int\n";
        /// @note snapshot() 返回一份诊断列表。范围 for 让这份临时列表活到循环结束，
        ///       auto 从元素推导出 Ros2Diagnostic，const auto& 逐条借用元素，不复制。
        for (const auto& diagnostic : diagnostics->snapshot()) {
            /// @note '\n' 是一个换行字符；上面的 "\n" 是只含换行字符的字符串字面量。
            std::cout << "diagnostic " << diagnostic.code << ": " << diagnostic.detail << '\n';
        }
        std::cout << "session: " << session.string() << '\n';
        std::cout << "metadata: " << (session / "metadata.yaml").string() << '\n';
        return 0;
    }

}  // namespace

/// @note main() 的 int 返回值就是进程退出码，0 成功、1 失败。

/// @param argc 参数个数。

/// @param argv 参数数组。

/// @return 进程退出码。
int main(int argc, char** argv) {
    /// @note 你想让程序接受一个输出根目录，不给就写到当前目录。
    ///       char** 是指向 char* 的指针，argc 把程序名也数进去，
    ///       所以 argv[1] 是第一个用户参数。
    ///       ?: 的写法是 条件 ? 真值 : 假值。只有 argc > 1 时才读 argv[1]，
    ///       两个分支各自构造一个 path，实际只有选中的那个会执行。
    const std::filesystem::path root =
        argc > 1 ? std::filesystem::path(argv[1]) : std::filesystem::path(".");
    /// @note CMake 用 ROBOT_MCAP_ROS2_SOURCE_MODULE 宏把模块的绝对路径编进程序，
    ///       你不用自己找 .so；想换模块文件就把路径作为第二个参数传进来。
    ///       这个宏由预处理器替换成字符串字面量，path(...) 用它构造路径对象。
    const std::filesystem::path module_path =
        argc > 2 ? std::filesystem::path(argv[2])
                 : std::filesystem::path(ROBOT_MCAP_ROS2_SOURCE_MODULE);

    /// @note 创建发布节点和订阅节点之前先初始化 ROS 2。run_example() 返回后这些对象
    ///       先销毁，main() 最后才关闭 ROS 2。
    ///       nullptr 是 C++ 的空指针字面量。这里不把参数交给 ROS 2，
    ///       因为本程序的路径参数已经在上面自己处理了。
    rclcpp::init(0, nullptr);
    int result = 0;
    /// @note run_example() 抛异常时，C++ 先析构已经构造好的局部对象，
    ///       PluginRuntime 的析构函数会收尾还在运行的插件。
    ///       正常路径你显式 stop()，这样能检查结果，确认写入完成之后再写 metadata.yaml。
    ///       try 的作用域从左边花括号开始，只有其中抛出的匹配异常才会进下面的 catch。
    try {
        result = run_example(root, module_path);
    } catch (const std::exception& error) {
        /// @note std::runtime_error 继承自 std::exception。catch 用基类的 const 引用接住
        ///       异常对象，error.what() 通过虚函数取得实际错误详情，cerr 写到标准错误。
        std::cerr << "04_ros2_record failed: " << error.what() << '\n';
        result = 1;
    }
    if (rclcpp::ok()) {
        rclcpp::shutdown();
    }
    return result;
}
