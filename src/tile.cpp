#include "sdmap/tile.h"

#include <fcntl.h>
#include <sys/mman.h>
#include <sys/stat.h>
#include <unistd.h>

#include <cerrno>
#include <cstring>

namespace sdmap {

std::shared_ptr<Tile> Tile::open(const std::string& path, std::string* err) {
  int fd = ::open(path.c_str(), O_RDONLY);
  if (fd < 0) {
    if (err) *err = path + ": " + std::strerror(errno);
    return nullptr;
  }
  struct stat st {};
  if (::fstat(fd, &st) != 0 || st.st_size == 0) {
    if (err) *err = path + ": empty or unreadable";
    ::close(fd);
    return nullptr;
  }
  size_t size = static_cast<size_t>(st.st_size);
  void* data = ::mmap(nullptr, size, PROT_READ, MAP_PRIVATE, fd, 0);
  ::close(fd);
  if (data == MAP_FAILED) {
    if (err) *err = path + ": mmap failed: " + std::strerror(errno);
    return nullptr;
  }

  flatbuffers::Verifier verifier(static_cast<const uint8_t*>(data), size);
  if (!fb::VerifyTileBuffer(verifier)) {
    ::munmap(data, size);
    if (err) *err = path + ": not a valid map tile";
    return nullptr;
  }

  std::shared_ptr<Tile> t(new Tile());
  t->data_ = data;
  t->size_ = size;
  t->root_ = fb::GetTile(data);
  return t;
}

Tile::~Tile() {
  if (data_) ::munmap(data_, size_);
}

const fb::Node* Tile::find_node(int64_t node_id) const {
  const auto* nodes = root_->nodes();
  if (!nodes) return nullptr;
  size_t lo = 0, hi = nodes->size();
  while (lo < hi) {
    size_t mid = (lo + hi) / 2;
    int64_t v = nodes->Get(mid)->id();
    if (v < node_id)
      lo = mid + 1;
    else
      hi = mid;
  }
  if (lo < nodes->size() && nodes->Get(lo)->id() == node_id) return nodes->Get(lo);
  return nullptr;
}

}  // namespace sdmap
