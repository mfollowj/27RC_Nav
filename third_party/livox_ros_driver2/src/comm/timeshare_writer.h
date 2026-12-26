#ifndef LIVOX_ROS_DRIVER2_TIMESHARE_WRITER_H_
#define LIVOX_ROS_DRIVER2_TIMESHARE_WRITER_H_

#include <cstdint>
#include <cstring>
#include <string>

#include <fcntl.h>
#include <sys/mman.h>
#include <sys/stat.h>
#include <time.h>
#include <unistd.h>

namespace livox_ros {

constexpr uint32_t kTimeShareMagic = 0x54534852u;  // "TSHR"
constexpr uint32_t kTimeShareVersion = 1u;
constexpr const char* kDefaultTimeSharePath = "/tmp/timeshare";

#pragma pack(push, 1)
struct LivoxTimeShare {
  uint32_t magic;           // 0x54534852 ("TSHR")
  uint32_t version;         // 1
  uint32_t seq;             // seqlock: odd = writing, even = stable snapshot
  uint32_t time_type;       // Livox SDK2 time_type (0=NoSync, 1=gPTP/PTP, 2=GPS)
  int64_t  lidar_stamp_ns;  // scan end timestamp in lidar clock domain (ns)
  int64_t  scan_start_ns;   // scan start timestamp in lidar clock domain (ns)
  int64_t  host_mono_ns;    // host CLOCK_MONOTONIC at write time (ns)
  int64_t  host_wall_ns;    // host CLOCK_REALTIME at write time (ns)
};
#pragma pack(pop)

static_assert(sizeof(LivoxTimeShare) == 48, "LivoxTimeShare ABI must be 48 bytes");

class TimeShareWriter {
 public:
  TimeShareWriter() = default;
  ~TimeShareWriter() { close(); }

  TimeShareWriter(const TimeShareWriter&) = delete;
  TimeShareWriter& operator=(const TimeShareWriter&) = delete;

  bool open_or_create(const std::string& path = kDefaultTimeSharePath) {
    close();
    if (path.empty()) {
      return false;
    }

    int fd = ::open(path.c_str(), O_RDWR | O_CREAT, 0666);
    if (fd < 0) {
      return false;
    }

    // Ensure 0666 regardless of process umask so multi-user / systemd services can read/write.
    (void)::fchmod(fd, 0666);

    struct stat st {};
    if (::fstat(fd, &st) != 0 || st.st_size != static_cast<off_t>(sizeof(LivoxTimeShare))) {
      if (::ftruncate(fd, static_cast<off_t>(sizeof(LivoxTimeShare))) != 0) {
        ::close(fd);
        return false;
      }
    }

    void* addr = ::mmap(nullptr, sizeof(LivoxTimeShare), PROT_READ | PROT_WRITE, MAP_SHARED, fd, 0);
    if (addr == MAP_FAILED) {
      ::close(fd);
      return false;
    }

    fd_ = fd;
    shm_ = static_cast<LivoxTimeShare*>(addr);
    path_ = path;

    uint32_t existing_magic = __atomic_load_n(&shm_->magic, __ATOMIC_RELAXED);
    uint32_t existing_ver = __atomic_load_n(&shm_->version, __ATOMIC_RELAXED);
    if (existing_magic == kTimeShareMagic && existing_ver == kTimeShareVersion) {
      uint32_t cur_seq = __atomic_load_n(&shm_->seq, __ATOMIC_RELAXED);
      seq_ = (cur_seq & 1u) ? (cur_seq + 1u) : cur_seq;
      if (cur_seq & 1u) {
        __atomic_store_n(&shm_->seq, seq_, __ATOMIC_RELEASE);
      }
    } else {
      std::memset(shm_, 0, sizeof(LivoxTimeShare));
      seq_ = 0u;
      __atomic_store_n(&shm_->version, kTimeShareVersion, __ATOMIC_RELAXED);
      __atomic_store_n(&shm_->seq, seq_, __ATOMIC_RELAXED);
      __atomic_thread_fence(__ATOMIC_RELEASE);
      __atomic_store_n(&shm_->magic, kTimeShareMagic, __ATOMIC_RELEASE);
    }
    return true;
  }

  bool write(int64_t lidar_stamp_ns, int64_t scan_start_ns, uint32_t time_type) {
    return writeWithHostTimes(lidar_stamp_ns, scan_start_ns, time_type, nowMonoNs(), nowWallNs());
  }

  bool writeWithHostTimes(int64_t lidar_stamp_ns,
                          int64_t scan_start_ns,
                          uint32_t time_type,
                          int64_t host_mono_ns,
                          int64_t host_wall_ns) {
    if (!shm_) {
      return false;
    }

    // Seqlock write protocol: increment seq to odd -> release fence -> write fields -> release fence -> even seq.
    uint32_t odd_seq = (seq_ & ~1u) + 1u;
    if (odd_seq == 0u) {
      odd_seq = 1u;
    }
    __atomic_store_n(&shm_->seq, odd_seq, __ATOMIC_RELAXED);
    __atomic_thread_fence(__ATOMIC_RELEASE);

    __atomic_store_n(&shm_->magic, kTimeShareMagic, __ATOMIC_RELAXED);
    __atomic_store_n(&shm_->version, kTimeShareVersion, __ATOMIC_RELAXED);
    __atomic_store_n(&shm_->time_type, time_type, __ATOMIC_RELAXED);
    __atomic_store_n(&shm_->lidar_stamp_ns, lidar_stamp_ns, __ATOMIC_RELAXED);
    __atomic_store_n(&shm_->scan_start_ns, scan_start_ns, __ATOMIC_RELAXED);
    __atomic_store_n(&shm_->host_mono_ns, host_mono_ns, __ATOMIC_RELAXED);
    __atomic_store_n(&shm_->host_wall_ns, host_wall_ns, __ATOMIC_RELAXED);

    __atomic_thread_fence(__ATOMIC_RELEASE);
    seq_ = odd_seq + 1u;
    if (seq_ == 0u) {
      seq_ = 2u;
    }
    __atomic_store_n(&shm_->seq, seq_, __ATOMIC_RELEASE);
    return true;
  }

  void close() {
    if (shm_) {
      ::munmap(shm_, sizeof(LivoxTimeShare));
      shm_ = nullptr;
    }
    if (fd_ >= 0) {
      ::close(fd_);
      fd_ = -1;
    }
    path_.clear();
    seq_ = 0u;
  }

  bool isOpen() const { return shm_ != nullptr; }
  const std::string& path() const { return path_; }
  uint32_t seq() const { return seq_; }

  static int64_t nowMonoNs() {
    struct timespec ts {};
    ::clock_gettime(CLOCK_MONOTONIC, &ts);
    return static_cast<int64_t>(ts.tv_sec) * 1000000000LL + static_cast<int64_t>(ts.tv_nsec);
  }

  static int64_t nowWallNs() {
    struct timespec ts {};
    ::clock_gettime(CLOCK_REALTIME, &ts);
    return static_cast<int64_t>(ts.tv_sec) * 1000000000LL + static_cast<int64_t>(ts.tv_nsec);
  }

 private:
  int fd_ = -1;
  LivoxTimeShare* shm_ = nullptr;
  std::string path_;
  uint32_t seq_ = 0u;
};

}  // namespace livox_ros

#endif  // LIVOX_ROS_DRIVER2_TIMESHARE_WRITER_H_
