#ifndef IFR_ROS2_CV__PACKAGE_IFR_WATCHER__FILES__HPP
#define IFR_ROS2_CV__PACKAGE_IFR_WATCHER__FILES__HPP

#include "ifr_common/common.h"
#include <fstream>
#include <string>
#include <sys/types.h>
namespace ifr_watcher::files {


    template<typename T, typename... Args>
    FORCE_INLINE void read_fields(std::istream &file, T &f) {
        file >> f;
    }
    template<typename T, typename... Args>
    FORCE_INLINE void read_fields(std::istream &file, T &f, Args &...fs) {
        file >> f;
        read_fields(file, fs...);
    }


#define IFR_WATCHER_FILE_FIELD(idx, type, name) /*idx*/ type name

    struct StatFile {
        IFR_WATCHER_FILE_FIELD(0, int, pid);          ///< 进程标识．
        IFR_WATCHER_FILE_FIELD(1, std::string, comm); ///< 可执行文件的文件名, 包括路径. 该文件是否可见取决于该文件是否已被交换出内存.
        IFR_WATCHER_FILE_FIELD(2, char, state);       ///< "RSDZT" 中的一个, R 是正在运行, S 是 在可中断的就绪态中睡眠, D 是在不可中断的等待或交换态中睡眠, Z 是僵死, T 是被跟踪或被停止(由于收到信号).
        IFR_WATCHER_FILE_FIELD(3, int, ppid);         ///< 父进程 PID.
        IFR_WATCHER_FILE_FIELD(4, int, pgrp);         ///< 进程的进程组 ID.
        IFR_WATCHER_FILE_FIELD(5, int, session);      ///< 进程的会话 ID.
        IFR_WATCHER_FILE_FIELD(6, int, tty);          ///< 进程所使用终端.
        IFR_WATCHER_FILE_FIELD(7, int, tpgid);        ///< 当前拥有该进程所连接终端的进程所在的进程 组 ID.
        IFR_WATCHER_FILE_FIELD(8, uint, flags);       ///< 进程标志. 目前每个标志都设了数学位, 所以输出里就不包括该位. crt0.s 检查数学仿真这可能是一个bug, 因为不是每个进程都是用 c 编译的程序. 数学位应该是十进制的 4, 而跟踪位应该是十进制的 10.
        IFR_WATCHER_FILE_FIELD(9, uint, minflt);      ///< 进程所导致的小错误（minor faults）数目, 这样的小错误（minor faults）不需要从磁盘重新载入一个内存页.
        IFR_WATCHER_FILE_FIELD(10, uint, cminflt);    ///< 进程及其子进程所导致的小错误（minor faults）数目.
        IFR_WATCHER_FILE_FIELD(11, uint, majflt);     ///< 进程所导致的大错误（major faults）数目, 这样的大错误（major faults）需要重新载入内存页.
        IFR_WATCHER_FILE_FIELD(12, uint, cmajflt);    ///< 进程及其子进程所导致的大错误（major faults）数目.
        IFR_WATCHER_FILE_FIELD(13, int, utime);       ///< 进程被调度进用户态的时间(以 jiffy 为单位, 1 jiffy=1/100 秒，另外不同硬件体系略有不同).
        IFR_WATCHER_FILE_FIELD(14, int, stime);       ///< 进程被调度进内核态的时间, 以 jiffy 为单位.
        IFR_WATCHER_FILE_FIELD(15, int, cutime);      ///< 进程及其子进程被调度进用户态的时间, 以 jiffy 为单位.
        IFR_WATCHER_FILE_FIELD(16, int, cstime);      ///< 进程及其子进程被调度进内核态的时间, 以 jiffy 为单位.
        IFR_WATCHER_FILE_FIELD(17, int, counter);     ///< 如果进程不是当前正在运行的进程, 就是进程在下个时间片当前可以拥有的最大时间, 以 jiffy 为单位. 如果进程是当前正在运行的进程, 就是当前时间片中所剩下 jiffy 数目.
        IFR_WATCHER_FILE_FIELD(18, int, priority);    ///< 标准优先数只再加上 15, 在内核里该值总是正的.
        IFR_WATCHER_FILE_FIELD(19, uint, timeout);    ///< 当前至进程的下一次间歇时间, 以 jiffy 为单位.
        IFR_WATCHER_FILE_FIELD(20, uint, itrealvalue);///< 由于计时间隔导致的下一个 SIGALRM 发送进程的时延，以 jiffy 为单位.
        IFR_WATCHER_FILE_FIELD(21, int, starttime);   ///< 进程自系统启动以来的开始时间, 以 jiffy 为单位.
        IFR_WATCHER_FILE_FIELD(22, uint, vsize);      ///< 虚拟内存大小.
        IFR_WATCHER_FILE_FIELD(23, uint, rss);        ///< Resident Set Size（驻留大小）: 进程所占用的真实内存大小, 以页为单位, 为便于管理而减去了 3. rss 只包括正文, 数据以及堆栈的空间, 但不包括尚未要求装入内存的或已被交换出去的.
        IFR_WATCHER_FILE_FIELD(24, uint, rlim);       ///< 当前进程的 rss 限制, 以字节为单位, 通常为 2,147,483,647.
        IFR_WATCHER_FILE_FIELD(25, uint, startcode);  ///< 正文部分地址下限.
        IFR_WATCHER_FILE_FIELD(26, uint, endcode);    ///< 正文部分地址上限.
        IFR_WATCHER_FILE_FIELD(27, uint, startstack); ///< 堆栈开始地址.
        IFR_WATCHER_FILE_FIELD(28, uint, kstkesp);    ///< esp(32 位堆栈指针) 的当前值, 与在进程的内核堆栈页得到的一致.
        IFR_WATCHER_FILE_FIELD(29, uint, kstkeip);    ///< EIP(32 位指令指针)的当前值.
        IFR_WATCHER_FILE_FIELD(30, int, signal);      ///< 待处理信号的 bitmap(通常为 0).
        IFR_WATCHER_FILE_FIELD(31, int, blocked);     ///< 被阻塞信号的 bitmap(对 shell 通常是 0, 2)．
        IFR_WATCHER_FILE_FIELD(32, int, sigignore);   ///< 被忽略信号的 bitmap.
        IFR_WATCHER_FILE_FIELD(33, int, sigcatch);    ///< 被俘获信号的 bitmap.
        IFR_WATCHER_FILE_FIELD(34, uint, wchan);      ///< 进程在其中等待的通道, 实际是一个系统调用的地址. 如果你需要文本格式的, 也可以在名字列表中找到. (如果有最新版本的 /etc/psdatabase, 你可以在 ps -l 的结果中的 WCHAN 域看到)

        inline void read(std::istream &file) noexcept {
            read_fields(file,
                        this->pid, this->comm, this->state,
                        this->ppid, this->pgrp, this->session,
                        this->tty, this->tpgid, this->flags,
                        this->minflt, this->cminflt, this->majflt,
                        this->cmajflt, this->utime, this->stime,
                        this->cutime, this->cstime, this->counter,
                        this->priority, this->timeout, this->itrealvalue,
                        this->starttime, this->vsize, this->rss, this->rlim,
                        this->startcode, this->endcode, this->startstack,
                        this->kstkesp, this->kstkeip, this->signal,
                        this->blocked, this->sigignore, this->sigcatch,
                        this->wchan);
        }
    };
#undef IFR_WATCHER_FILE_FIELD
}// namespace ifr_watcher::files
#endif// IFR_ROS2_CV__PACKAGE_IFR_WATCHER__FILES__HPP
