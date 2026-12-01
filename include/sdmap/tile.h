// A single memory-mapped map tile. The file is mmap'ed read-only, verified
// once, and then read in place through the generated FlatBuffers accessors.
#pragma once

#include <atomic>
#include <cstdint>
#include <memory>
#include <string>

#include "map_tile_generated.h"

namespace sdmap {

class Tile {
 public:
  // Maps and verifies `path`. Returns nullptr and fills `err` on failure.
  static std::shared_ptr<Tile> open(const std::string& path, std::string* err);
  ~Tile();
  Tile(const Tile&) = delete;
  Tile& operator=(const Tile&) = delete;

  const fb::Tile* root() const { return root_; }
  uint32_t id() const { return root_->tile_id(); }
  size_t bytes() const { return size_; }

  // Binary search over the id-sorted node table.
  const fb::Node* find_node(int64_t node_id) const;

  // Logical timestamp of the most recent read, used for LRU eviction.
  mutable std::atomic<uint64_t> last_used{0};

 private:
  Tile() = default;
  void* data_ = nullptr;
  size_t size_ = 0;
  const fb::Tile* root_ = nullptr;
};

}  // namespace sdmap
