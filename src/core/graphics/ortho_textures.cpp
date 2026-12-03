// SPDX-FileCopyrightText: 2026 Juan Maria Gomez Lopez <juan-maria.gomez-lopez@tutamail.com>
// SPDX-License-Identifier: MIT

#include "ortho_textures.hpp"

#include <algorithm>
#include <cmath>
#include <limits>
#include <unordered_set>

#include "ds/common/log.hpp"

namespace ds::graphics::detail {
namespace {

// Not in the GL 4.5 core header: EXT/ARB_texture_filter_anisotropic (core in 4.6), which
// every desktop driver offers. Set only if querying the limit raises no error.
constexpr GLenum kMaxAnisotropy = 0x84FF;
constexpr GLenum kTextureMaxAnisotropy = 0x84FE;
constexpr int kFirstCapacity = 32;

}  // namespace

void OrthoTextures::setBudget(std::size_t bytes) {
    if (bytes != budget_) {
        budget_ = bytes;
        clear();
    }
}

void OrthoTextures::clear() {
    texture_ = gl::Texture();
    resident_.clear();
    free_.clear();
    capacity_ = 0;
    maxLayers_ = 0;
    tileSizePx_ = 0;
}

void OrthoTextures::beginFrame(const terrain::OrthoStreamer* streamer, std::uint64_t frame) {
    const std::uint64_t id = streamer != nullptr ? streamer->id() : 0;
    if (id != streamerId_) {
        // New terrain or imagery: the old tiles are of no use (the memory is kept).
        resident_.clear();
        free_.clear();
        for (int layer = capacity_ - 1; layer >= 0; --layer) {
            free_.push_back(layer);
        }
        streamerId_ = id;
    }
    streamer_ = streamer;
    firstView_ = frame != frame_;
    frame_ = frame;
    uploads_ = 0;
}

int OrthoTextures::residentLayer(const terrain::OrthoTileKey& key) {
    const auto it = resident_.find(key);
    if (it == resident_.end()) {
        return -1;
    }
    it->second.lastUsed = frame_;
    return it->second.layer;
}

int OrthoTextures::layerLimit(int tileSizePx) {
    if (maxLayers_ == 0 || tileSizePx != tileSizePx_) {
        GLint limit = 256;
        glGetIntegerv(GL_MAX_ARRAY_TEXTURE_LAYERS, &limit);
        const std::size_t perLayer = terrain::OrthoTile::bytesFor(tileSizePx);
        maxLayers_ = static_cast<int>(std::min<std::size_t>(
            static_cast<std::size_t>(std::max(limit, 1)), budget_ / perLayer));
    }
    return maxLayers_;
}

void OrthoTextures::prepare(std::span<const terrain::ChunkId> chunks) {
    bias_ = 0;
    if (streamer_ == nullptr || !streamer_->source()) {
        return;
    }
    // Layers this view may take besides those the earlier views of the frame use: the main
    // view (the first) leaves a quarter for the insets and for the tiles of the next frames;
    // an inset takes half of what is left, so that the next inset finds room too.
    const auto limit = static_cast<std::size_t>(layerLimit(streamer_->source()->options().tilePx));
    std::size_t taken = 0;
    for (const auto& [key, r] : resident_) {
        taken += r.lastUsed == frame_ ? 1U : 0U;
    }
    const std::size_t room = firstView_ ? limit * 3 / 4 : (limit - std::min(taken, limit)) / 2;

    // Tiles with (possible) imagery, in the order of the chunks (nearest first).
    std::vector<terrain::OrthoTileKey> tiles;
    for (const terrain::ChunkId& id : chunks) {
        for (const terrain::OrthoTileKey& key : terrain::OrthoStreamer::tilesOf(id)) {
            if (streamer_->find(key) != terrain::OrthoTileState::Empty) {
                tiles.push_back(key);
            }
        }
    }
    // The tiles the frame may show with a level bias, by level from the finest, nearest first,
    // and how many layers they cost beyond those the earlier views of the frame use.
    using Levels = std::vector<std::vector<terrain::OrthoTileKey>>;
    const auto plan = [&](int bias, Levels& levels) {
        levels.clear();
        std::size_t cost = 0;
        std::unordered_set<terrain::OrthoTileKey, terrain::OrthoTileKeyHash> seen;
        std::vector<terrain::OrthoTileKey> keys = tiles;
        for (terrain::OrthoTileKey& key : keys) {
            for (int m = 0; m < bias; ++m) {
                key = key.parent();
            }
        }
        for (int m = bias; m <= kMaxFallbackLevels; ++m) {
            std::vector<terrain::OrthoTileKey>& level = levels.emplace_back();
            for (terrain::OrthoTileKey& key : keys) {
                if (seen.insert(key).second &&
                    streamer_->find(key) != terrain::OrthoTileState::Empty) {
                    level.push_back(key);
                    const auto it = resident_.find(key);
                    cost += it == resident_.end() || it->second.lastUsed != frame_ ? 1U : 0U;
                }
                key = key.parent();
            }
        }
        return cost;
    };
    // Raise the level until the tiles and their stand-ins fit (if even the coarsest do not,
    // the nearest get the room).
    Levels levels;
    while (plan(bias_, levels) > room && bias_ < kMaxFallbackLevels) {
        ++bias_;
    }
    // Resident tiles are marked as used, so that no upload of this frame takes their layer.
    std::size_t owned = 0;
    for (const auto& level : levels) {
        for (const terrain::OrthoTileKey& key : level) {
            if (const auto it = resident_.find(key); it != resident_.end()) {
                owned += it->second.lastUsed != frame_ ? 1U : 0U;
                it->second.lastUsed = frame_;
            }
        }
    }
    // Uploads, coarsest level first: a few stand-ins cover the whole view at once, then the
    // detail follows, nearest first. Spending the frame's uploads on the detail of the first
    // chunks instead would leave the others without any image until their turn.
    for (auto level = levels.rbegin(); level != levels.rend(); ++level) {
        for (const terrain::OrthoTileKey& key : *level) {
            if (uploads_ >= kUploadsPerFrame) {
                return;
            }
            std::shared_ptr<const terrain::OrthoTile> tile;
            if (streamer_->find(key, &tile) != terrain::OrthoTileState::Ready) {
                continue;  // Not built yet.
            }
            if (const auto it = resident_.find(key); it == resident_.end()) {
                if (owned >= room || upload(key, *tile) < 0) {
                    return;  // This view's share, or every layer, is used.
                }
                ++owned;
            } else if (it->second.serial != tile->serial) {
                // Rebuilt with more data since it was uploaded.
                write(it->second.layer, *tile);
                it->second.serial = tile->serial;
            }
        }
    }
}

bool OrthoTextures::grow(int tileSizePx) {
    layerLimit(tileSizePx);
    tileSizePx_ = tileSizePx;
    if (capacity_ >= maxLayers_) {
        return false;
    }
    const int capacity = std::min(capacity_ == 0 ? kFirstCapacity : 2 * capacity_, maxLayers_);
    int levels = 1;
    for (int s = tileSizePx; s > 1; s >>= 1) {
        ++levels;
    }
    GLuint id = 0;
    glCreateTextures(GL_TEXTURE_2D_ARRAY, 1, &id);
    gl::Texture texture(id);
    glTextureStorage3D(id, levels, GL_SRGB8_ALPHA8, tileSizePx, tileSizePx, capacity);
    glTextureParameteri(id, GL_TEXTURE_MIN_FILTER, GL_LINEAR_MIPMAP_LINEAR);
    glTextureParameteri(id, GL_TEXTURE_MAG_FILTER, GL_LINEAR);
    glTextureParameteri(id, GL_TEXTURE_WRAP_S, GL_CLAMP_TO_EDGE);
    glTextureParameteri(id, GL_TEXTURE_WRAP_T, GL_CLAMP_TO_EDGE);
    while (glGetError() != GL_NO_ERROR) {
    }
    GLfloat anisotropy = 1.0F;
    glGetFloatv(kMaxAnisotropy, &anisotropy);
    if (glGetError() == GL_NO_ERROR && anisotropy > 1.0F) {
        glTextureParameterf(id, kTextureMaxAnisotropy, std::min(anisotropy, 8.0F));
    }
    if (capacity_ > 0) {
        for (int level = 0; level < levels; ++level) {
            const int s = std::max(tileSizePx >> level, 1);
            glCopyImageSubData(texture_.id(), GL_TEXTURE_2D_ARRAY, level, 0, 0, 0, id,
                               GL_TEXTURE_2D_ARRAY, level, 0, 0, 0, s, s, capacity_);
        }
    }
    for (int layer = capacity - 1; layer >= capacity_; --layer) {
        free_.push_back(layer);
    }
    texture_ = std::move(texture);
    log::debug("Orthophoto texture array: {} layers ({:.0f} MB)", capacity,
               static_cast<double>(terrain::OrthoTile::bytesFor(tileSizePx)) * capacity / 1.0e6);
    capacity_ = capacity;
    return true;
}

int OrthoTextures::freeLayer() {
    if (free_.empty()) {
        // The least recently used tile that this frame does not need.
        auto oldest = resident_.end();
        std::uint64_t used = std::numeric_limits<std::uint64_t>::max();
        for (auto it = resident_.begin(); it != resident_.end(); ++it) {
            if (it->second.lastUsed < frame_ && it->second.lastUsed < used) {
                used = it->second.lastUsed;
                oldest = it;
            }
        }
        if (oldest == resident_.end()) {
            return -1;  // Every layer is in use this frame: ancestors stand in.
        }
        free_.push_back(oldest->second.layer);
        resident_.erase(oldest);
    }
    const int layer = free_.back();
    free_.pop_back();
    return layer;
}

int OrthoTextures::upload(const terrain::OrthoTileKey& key, const terrain::OrthoTile& tile) {
    if (uploads_ >= kUploadsPerFrame) {
        return -1;
    }
    if (tile.sizePx != tileSizePx_) {
        clear();  // Tiles of another size (never mixed in one streamer).
    }
    if (capacity_ == 0 || (free_.empty() && capacity_ < maxLayers_)) {
        static_cast<void>(grow(tile.sizePx));  // Otherwise a used layer is taken over.
    }
    const int layer = freeLayer();
    if (layer < 0) {
        return -1;
    }
    write(layer, tile);
    resident_[key] = Resident{layer, frame_, tile.serial};
    return layer;
}

void OrthoTextures::write(int layer, const terrain::OrthoTile& tile) {
    for (int mip = 0; mip < tile.mipCount(); ++mip) {
        const int s = std::max(tile.sizePx >> mip, 1);
        glTextureSubImage3D(texture_.id(), mip, 0, 0, layer, s, s, 1, GL_RGBA, GL_UNSIGNED_BYTE,
                            tile.rgba.data() + tile.mipOffset(mip));
    }
    ++uploads_;
}

bool OrthoTextures::slotsFor(const terrain::ChunkId& id, OrthoSlots& slots) {
    bool any = false;
    const auto keys = terrain::OrthoStreamer::tilesOf(id);
    for (std::size_t s = 0; s < keys.size(); ++s) {
        slots[s] = glm::vec4(-1.0F, 1.0F, 0.0F, 0.0F);
        if (streamer_ == nullptr) {
            continue;
        }
        const terrain::OrthoTileKey key = keys[s];
        terrain::OrthoTileKey k = key;
        for (int m = 0; m < bias_; ++m) {
            k = k.parent();  // Over the budget: coarser tiles for every chunk.
        }
        // The finest resident tile (prepare() uploaded what the frame allows).
        for (int m = bias_; m <= kMaxFallbackLevels; ++m, k = k.parent()) {
            if (streamer_->find(k) == terrain::OrthoTileState::Empty) {
                break;  // No imagery here at all.
            }
            const int layer = residentLayer(k);
            if (layer < 0) {
                continue;  // Not on the GPU yet: try the parent.
            }
            const float scale = std::ldexp(1.0F, -m);
            slots[s] = glm::vec4(static_cast<float>(layer), scale,
                                 static_cast<float>(key.ix - (k.ix << m)) * scale,
                                 static_cast<float>(key.iz - (k.iz << m)) * scale);
            any = true;
            break;
        }
    }
    return any;
}

OrthoTextureStats OrthoTextures::stats() const noexcept {
    OrthoTextureStats s;
    s.residentTiles = resident_.size();
    s.capacity = static_cast<std::size_t>(capacity_);
    s.bytes = tileSizePx_ > 0
                  ? terrain::OrthoTile::bytesFor(tileSizePx_) * static_cast<std::size_t>(capacity_)
                  : 0;
    s.uploads = uploads_;
    return s;
}

}  // namespace ds::graphics::detail
