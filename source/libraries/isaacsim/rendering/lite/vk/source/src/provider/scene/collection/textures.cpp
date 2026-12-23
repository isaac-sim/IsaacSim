#include "context.h"

namespace ovr::provider::collection {

std::string texture_binding_key(std::string_view path, bool srgb){
    std::string key(path);
    key += srgb ? "\nsRGB" : "\nraw";
    return key;
}

std::string content_slot_key(const std::string& content, bool srgb){
    return content + (srgb ? "\x01" : "\x00");
}

int find_content_entry(const std::string& content, bool srgb, bool exact){
    if (content.empty()) return -1;
    auto hit = g_texture_content_index.find(content_slot_key(content, srgb));
    if (hit != g_texture_content_index.end()) return hit->second;
    if (exact) return -1;
    hit = g_texture_content_index.find(content_slot_key(content, !srgb));
    return hit != g_texture_content_index.end() ? hit->second : -1;
}

// MurmurHash3 x64_128 (Austin Appleby, public domain).
// Adapted to use memcpy for unaligned block loads; see context.h.
uint64_t mm_rotl64(uint64_t x, int r){ return (x << r) | (x >> (64 - r)); }

uint64_t mm_fmix64(uint64_t k){
    k ^= k >> 33; k *= 0xff51afd7ed558ccdULL;
    k ^= k >> 33; k *= 0xc4ceb9fe1a85ec53ULL;
    k ^= k >> 33;
    return k;
}

void murmur3_x64_128(const uint8_t* data, size_t len, uint64_t out[2]){
    const uint64_t c1 = 0x87c37b91114253d5ULL, c2 = 0x4cf5ad432745937fULL;
    uint64_t h1 = 0, h2 = 0;
    const size_t nblocks = len / 16;
    for (size_t i = 0; i < nblocks; ++i) {
        uint64_t k1, k2;
        std::memcpy(&k1, data + i * 16, 8);
        std::memcpy(&k2, data + i * 16 + 8, 8);
        k1 *= c1; k1 = mm_rotl64(k1, 31); k1 *= c2; h1 ^= k1;
        h1 = mm_rotl64(h1, 27); h1 += h2; h1 = h1 * 5 + 0x52dce729;
        k2 *= c2; k2 = mm_rotl64(k2, 33); k2 *= c1; h2 ^= k2;
        h2 = mm_rotl64(h2, 31); h2 += h1; h2 = h2 * 5 + 0x38495ab5;
    }
    const uint8_t* tail = data + nblocks * 16;
    uint64_t k1 = 0, k2 = 0;
    switch (len & 15) {
    case 15: k2 ^= (uint64_t)tail[14] << 48; [[fallthrough]];
    case 14: k2 ^= (uint64_t)tail[13] << 40; [[fallthrough]];
    case 13: k2 ^= (uint64_t)tail[12] << 32; [[fallthrough]];
    case 12: k2 ^= (uint64_t)tail[11] << 24; [[fallthrough]];
    case 11: k2 ^= (uint64_t)tail[10] << 16; [[fallthrough]];
    case 10: k2 ^= (uint64_t)tail[9]  << 8;  [[fallthrough]];
    case  9: k2 ^= (uint64_t)tail[8];
             k2 *= c2; k2 = mm_rotl64(k2, 33); k2 *= c1; h2 ^= k2;
             [[fallthrough]];
    case  8: k1 ^= (uint64_t)tail[7]  << 56; [[fallthrough]];
    case  7: k1 ^= (uint64_t)tail[6]  << 48; [[fallthrough]];
    case  6: k1 ^= (uint64_t)tail[5]  << 40; [[fallthrough]];
    case  5: k1 ^= (uint64_t)tail[4]  << 32; [[fallthrough]];
    case  4: k1 ^= (uint64_t)tail[3]  << 24; [[fallthrough]];
    case  3: k1 ^= (uint64_t)tail[2]  << 16; [[fallthrough]];
    case  2: k1 ^= (uint64_t)tail[1]  << 8;  [[fallthrough]];
    case  1: k1 ^= (uint64_t)tail[0];
             k1 *= c1; k1 = mm_rotl64(k1, 31); k1 *= c2; h1 ^= k1;
             break;
    default: break;
    }
    h1 ^= len; h2 ^= len;
    h1 += h2; h2 += h1;
    h1 = mm_fmix64(h1); h2 = mm_fmix64(h2);
    h1 += h2; h2 += h1;
    out[0] = h1; out[1] = h2;
}

bool texture_dedup_enabled(){
    static const bool on = [] {
        const char* e = std::getenv("OVGL_TEXTURE_DEDUP");
        return !(e && e[0] == '0' && e[1] == '\0');
    }();
    return on;
}

std::string content_digest(const std::vector<uint8_t>& bytes){
    if (!texture_dedup_enabled()) return {};
    uint64_t h[2] = {0, 0};
    murmur3_x64_128(bytes.data(), bytes.size(), h);

    char buf[64];
    std::snprintf(buf, sizeof buf, "%016llx%016llx:%llu",
                  (unsigned long long)h[0], (unsigned long long)h[1],
                  (unsigned long long)bytes.size());
    return std::string(buf);
}

std::string texture_file_identity(const std::string& resolved){
    std::string file = resolved;
    const size_t bracket = resolved.find('[');
    if (bracket != std::string::npos && resolved.back() == ']')
        file = resolved.substr(0, bracket);
    std::error_code size_error, time_error;
    const auto size = std::filesystem::file_size(file, size_error);
    const auto mtime = std::filesystem::last_write_time(file, time_error);
    if (size_error || time_error) return {};
    return std::to_string((unsigned long long)size) + ":" +
           std::to_string((long long)mtime.time_since_epoch().count());
}

namespace {
/* Source bytes of a plain file or a "package[inner]" packaged path. False with g_err set. */
bool read_texture_bytes(const std::string &local_path,
                        ovgl::detail::UsdzArchiveCache &archive_cache,
                        ovgl::detail::AssetReadBatch *asset_reads, std::vector<uint8_t> &bytes) {
    const size_t bracket = local_path.find('[');
    if (bracket != std::string::npos && local_path.back() == ']') {
        std::string archive_error;
        if (archive_cache.read_entry(
                local_path.substr(0, bracket),
                local_path.substr(bracket + 1, local_path.size() - bracket - 2), bytes,
                archive_error))
            return true;
        g_err = std::move(archive_error);
        return false;
    }
    return asset_reads && ovgl::detail::AssetReadBatch::eligible(local_path)
               ? asset_reads->read(local_path, bytes, g_err)
               : ovgl::detail::read_asset_bytes(local_path, bytes, g_err);
}
} // namespace

bool cpu_texture_mips() {
    const char *setting = std::getenv("OVR_CPU_TEXTURE_MIPS");
    return setting && std::strcmp(setting, "0") != 0;
}

std::string texture_decode_identity(const std::string &content) {
    if (content.empty()) return {};
    return content + ":" + std::to_string(max_texture_size()) +
           (cpu_texture_mips() ? ":mips" : ":base");
}

int max_texture_size(){
    static const int cap = [] {
        const char* e = std::getenv("OVGL_MAX_TEX_SIZE");
        if (!e || !e[0]) return kDefaultMaxTexSize;
        char* end = nullptr;
        const long v = std::strtol(e, &end, 10);
        if (end == e || *end) return kDefaultMaxTexSize;   /* unparseable */
        if (v == 0) return 0;                              /* explicit opt-out */
        return v > 0 ? (int)v : kDefaultMaxTexSize;
    }();
    return cap;
}

bool box_downsample_rgba8(std::vector<uint8_t>& pixels, int& w, int& h, int cap){
    return ovr::images::boxDownsample(pixels,w,h,cap);
}

void capped_dims(int* w, int* h, int cap){
    if (cap <= 0 || (*w <= cap && *h <= cap) || *w <= 0 || *h <= 0) return;
    while (*w > cap || *h > cap) {
        *w = (*w + 1) / 2;
        *h = (*h + 1) / 2;
    }
}

int mip_level_count(int w, int h){
    int n = 1;
    while (w > 1 || h > 1) { w = w > 1 ? w >> 1 : 1; h = h > 1 ? h >> 1 : 1; ++n; }
    return n;
}

size_t mip_chain_bytes(int w, int h){
    size_t total = 0;
    while (w > 1 || h > 1) {
        w = w > 1 ? w >> 1 : 1;
        h = h > 1 ? h >> 1 : 1;
        total += (size_t)w * (size_t)h * 4;
    }
    return total;
}

void build_mip_chain(const uint8_t* level0, int w, int h, uint8_t* out){
    const uint8_t* src = level0;
    int sw = w, sh = h;
    while (sw > 1 || sh > 1) {
        const int dw = sw > 1 ? sw >> 1 : 1;
        const int dh = sh > 1 ? sh >> 1 : 1;
        for (int y = 0; y < dh; ++y) {
            const int y0 = y * 2;
            const int y1 = (y0 + 1 < sh) ? y0 + 1 : y0;
            for (int x = 0; x < dw; ++x) {
                const int x0 = x * 2;
                const int x1 = (x0 + 1 < sw) ? x0 + 1 : x0;
                const uint8_t* a = &src[((size_t)y0 * sw + x0) * 4];
                const uint8_t* b = &src[((size_t)y0 * sw + x1) * 4];
                const uint8_t* c = &src[((size_t)y1 * sw + x0) * 4];
                const uint8_t* d = &src[((size_t)y1 * sw + x1) * 4];
                uint8_t* o = &out[((size_t)y * dw + x) * 4];
                for (int k = 0; k < 4; ++k)
                    o[k] = (uint8_t)((a[k] + b[k] + c[k] + d[k] + 2) / 4);
            }
        }
        src = out;
        out += (size_t)dw * (size_t)dh * 4;
        sw = dw;
        sh = dh;
    }
}

int decode_pool_threads(){
    static const int n = [] {
        const char* e = std::getenv("OVGL_DECODE_THREADS");
        if (e && e[0]) {
            char* end = nullptr;
            const long v = std::strtol(e, &end, 10);
            if (end != e && !*end && v >= 1) return (int)v;
        }
        const unsigned hw = std::thread::hardware_concurrency();
        // Decoding bounds a large scene's load: Moore Lane's 304 images take 46 s of decode, and in
        // the browser 16 threads open it in 31 instead of 45 s. Each thread holds one full-size
        // decode at a time.
        return hw > 3 ? (int)std::min(hw - 2, 16u) : 1;
    }();
    return n;
}

void pump_texture_uploads(){
    if (g_upload_pump) g_upload_pump(g_upload_pump_user);
}

void join_texture_decodes(){
    if (!g_decodes_pending) return;
    TextureDecodePool::instance().wait_all();
    g_decodes_pending = false;
    std::lock_guard<std::mutex> lk(g_decode_fail_mu);
    if (g_texture_allocation_error) {
        auto error = std::exchange(g_texture_allocation_error, {});
        // A failed buffer must not be returned as a memo hit on a later build.
        g_texture_decode_memo.clear();
        g_decode_failures.clear();
        std::rethrow_exception(error);
    }
    for (const std::string& f : g_decode_failures)
        /* logging: allow printf - Carb-free OpenGL provider diagnostics have no internal logging dependency. */
        std::fprintf(stderr, "[ovgl] texture decode failed (filled white): %s\n", f.c_str());
    g_decode_failures.clear();
}

void publish_texture_storage(size_t index){
    if (g_pending_udim.count(int(index))) return;
    auto& texture = g_textures[index];
    const auto& pixels = g_texture_pixels[index];
    const auto& mips = g_texture_mips[index];
    texture.pixels = pixels ? pixels->data() : nullptr;
    texture.mips = mips && !mips->empty() ? mips->data() : nullptr;
    texture.mip_levels = texture.mips ? mip_level_count(texture.width, texture.height) : 0;
}

const std::string& texture_cache_dir(){
    static const std::string dir = [] {
        const char* e = std::getenv("OVGL_TEX_CACHE");
        std::string d;
        if (e && e[0]) {
            if (std::string(e) == "0") return std::string();
            d = e;
        } else {
#if defined(__EMSCRIPTEN__)
            // Memory backs the file system: a cache would be a second copy of each texture
            // (content_cache.h).
            return std::string();
#endif
            const char* home = std::getenv("HOME");
            if (!home || !home[0]) return std::string();
            d = std::string(home) + "/.cache/ovgl-texcache";
        }
        std::error_code ec;
        std::filesystem::create_directories(d, ec);
        return ec ? std::string() : d;
    }();
    return dir;
}

std::string texture_cache_path(const std::string& content, int cap){
    const std::string& dir = texture_cache_dir();
    if (dir.empty() || content.empty()) return {};
    std::string key = content;
    for (char& c : key) if (c == ':') c = '-';   /* ':' is illegal on Windows */
    return dir + "/" + key + "-c" + std::to_string(cap) + ".ovtex";
}

bool read_texture_cache(const std::string& path, int w, int h,
                        std::vector<uint8_t>& level0, std::vector<uint8_t>& mips){
    if (path.empty()) return false;
    if (mips.empty())
        return ovr::readTextureBaseCache(path, w, h, level0, mip_chain_bytes(w, h));
    std::FILE* f = std::fopen(path.c_str(), "rb");
    if (!f) return false;
    TexCacheHeader hd{};
    bool ok = std::fread(&hd, sizeof hd, 1, f) == 1 &&
              std::memcmp(hd.magic, "OVTX", 4) == 0 && hd.version == 1 &&
              hd.width == w && hd.height == h &&
              hd.level0_bytes == level0.size() && hd.mip_bytes == mips.size();
    if (ok && !level0.empty())
        ok = std::fread(level0.data(), 1, level0.size(), f) == level0.size();
    if (ok && !mips.empty())
        ok = std::fread(mips.data(), 1, mips.size(), f) == mips.size();
    std::fclose(f);
    return ok;
}

void write_texture_cache(const std::string& path, int w, int h,
                         const std::vector<uint8_t>& level0,
                         const std::vector<uint8_t>& mips){
    if (path.empty()) return;
    /* Unique within the process; a cross-process collision just races two
     * identical payloads into the same atomic rename, which either way
     * publishes a complete file. (No getpid: this file builds on Windows.) */
    static std::atomic<unsigned> tmp_serial{0};
    const std::string tmp = path + ".tmp" + std::to_string(++tmp_serial);
    std::FILE* f = std::fopen(tmp.c_str(), "wb");
    if (!f) return;
    TexCacheHeader hd{};
    std::memcpy(hd.magic, "OVTX", 4);
    hd.version = 1;
    hd.width = w; hd.height = h;
    hd.level0_bytes = level0.size();
    hd.mip_bytes = mips.size();
    bool ok = std::fwrite(&hd, sizeof hd, 1, f) == 1 &&
              (level0.empty() ||
               std::fwrite(level0.data(), 1, level0.size(), f) == level0.size()) &&
              (mips.empty() ||
               std::fwrite(mips.data(), 1, mips.size(), f) == mips.size());
    std::fclose(f);
    std::error_code ec;
    if (ok) std::filesystem::rename(tmp, path, ec);
    if (!ok || ec) std::filesystem::remove(tmp, ec);
}

void decode_job(std::vector<uint8_t> bytes, std::shared_ptr<std::vector<uint8_t>> out,
                std::shared_ptr<std::vector<uint8_t>> mips,
                int capped_w, int capped_h, std::string resolved,
                std::string cache_path){
    // Keep base-only cache writes separate from the original full-chain format.
    // Existing complete entries can still supply the exact same base pixels.
    const bool base_only = mips && mips->empty() && (capped_w > 1 || capped_h > 1);
    const std::string write_path = !cache_path.empty() && base_only
        ? cache_path + ".level0" : cache_path;
    if (!write_path.empty() && mips &&
        (read_texture_cache(write_path, capped_w, capped_h, *out, *mips) ||
         (write_path != cache_path &&
          read_texture_cache(cache_path, capped_w, capped_h, *out, *mips)))) return;
    bool ok = false;
    try {
        auto image = ovr::images::decodeCached(bytes, max_texture_size());
        if (image.width == uint32_t(capped_w) && image.height == uint32_t(capped_h) &&
            image.pixels.size() == out->size()) {
            // Views can already retain out->data(); keep that allocation stable.
            std::memcpy(out->data(), image.pixels.data(), image.pixels.size());
            ok = true;
        }
    } catch (const std::exception &error) {
        /* Any decode failure, an allocation failure included, keeps the white
         * failure image below: an exception leaving this pool job would end the
         * process (TextureDecodePool::worker). */
        if (std::getenv("OVR_PROFILE_LOAD"))
            std::fprintf(stderr, "OVR texture-decode-failed path=%s error=%s\n", resolved.c_str(),
                         error.what());
    }
    if (!ok) {
        /* Bad body after a good header, or header/body mismatch: white + warn. */
        std::fill(out->begin(), out->end(), (uint8_t)255);
        std::lock_guard<std::mutex> lk(g_decode_fail_mu);
        g_decode_failures.push_back(std::move(resolved));
    }
    if (mips && !mips->empty())
        build_mip_chain(out->data(), capped_w, capped_h, mips->data());
    if (ok && !cache_path.empty() && mips)
        write_texture_cache(write_path, capped_w, capped_h, *out, *mips);
}

int register_texture(const std::string& resolved, bool srgb,
                     OvglTextureBytes pixels,
                     OvglTextureBytes mips,
                     int w, int h, std::string content){
    const int shared = find_content_entry(content, srgb, /*exact=*/true);
    if (shared >= 0) {
        ++g_texture_reg[(size_t)shared].paths;
        g_texture_index[texture_binding_key(resolved,srgb)] = shared;
        return shared;
    }

    GpuTextureData tex{};
    const auto completion = g_decode_done_by_buffer.find(pixels.get());
    const bool ready = completion == g_decode_done_by_buffer.end() ||
        completion->second->load(std::memory_order_acquire) == 1;
    // A queued worker may still resize these vectors. Do not inspect them yet.
    tex.pixels = ready && pixels ? pixels->data() : nullptr;
    tex.width = w;
    tex.height = h;
    tex.is_srgb = srgb ? 1 : 0;
    if (ready && mips && !mips->empty()) {
        tex.mips = mips->data();
        tex.mip_levels = mip_level_count(w, h);
    }
    g_texture_pixels.push_back(std::move(pixels));
    g_texture_mips.push_back(std::move(mips));
    g_textures.push_back(tex);
    g_texture_reg.push_back(TextureRegistration{ content, 1 });

    const int index = (int)g_textures.size() - 1;
    if (!g_texture_pixels.back()) g_skipped_texture_sources.emplace(index, resolved);
    if (!content.empty()) g_texture_content_index[content_slot_key(content, srgb)] = index;
    g_texture_index[texture_binding_key(resolved,srgb)] = index;
    /* New registry slot -> candidate for the pipelined-upload pump. Content
     * hits above return an EXISTING index, which is already listed or already
     * handed out — either way not re-listed, so no slot is uploaded twice by
     * the pump. (Harmless when no pump is installed: the list is build
     * scratch, cleared at the top of ovgl_scene_build.) */
    g_texture_untaken.push_back(index);
    return index;
}

namespace {
/* Queue the decode of encoded `bytes` into a new capped image of w by h (the job allocates it, by
 * default), and return its pixel and mip owners. Their completion flag is in
 * g_decode_done_by_buffer. */
std::pair<std::shared_ptr<std::vector<uint8_t>>, std::shared_ptr<std::vector<uint8_t>>>
queue_decode(std::vector<uint8_t> bytes, int w, int h, const std::string &resolved,
             const std::string &content) {
    const size_t pixel_bytes = size_t(w) * size_t(h) * 4;
    const size_t mip_bytes = cpu_texture_mips() ? mip_chain_bytes(w, h) : 0;
    const char *allocation_setting = std::getenv("OVR_WORKER_TEXTURE_ALLOC");
    const bool worker_allocate = decode_pool_threads() > 1 &&
                                 (!allocation_setting || std::strcmp(allocation_setting, "0") != 0);
    // Keep the decode as one allocation owner even when a consumer only needs
    // the base level. The memo's weak mip handle must remain lockable for a
    // live base-level owner (normally the mip vector is empty on Vulkan).
    struct Storage {
        std::vector<uint8_t> pixels, mips;
    };
    auto storage = std::make_shared<Storage>();
    auto owned = std::shared_ptr<std::vector<uint8_t>>(storage, &storage->pixels);
    auto mips = std::shared_ptr<std::vector<uint8_t>>(storage, &storage->mips);
    if (!worker_allocate) {
        owned->resize(pixel_bytes);
        mips->resize(mip_bytes);
    }
    const std::string cache_path = texture_cache_path(content, max_texture_size());
    if (decode_pool_threads() <= 1) {
        decode_job(std::move(bytes), owned, mips, w, h, resolved, cache_path);
        g_decodes_pending = true; /* so the join drains the failure list */
        join_texture_decodes();
    } else {
        g_decodes_pending = true;
        /* Per-job completion flag for the pipelined-upload pump: released by
         * the worker only after decode_job wrote the pixels AND the mip chain,
         * acquired by ovgl_scene_take_ready_textures before it hands the
         * buffer to the uploader. Keyed by the stable vector object, so
         * every registration sharing these pixels waits on this one job. */
        auto done = std::make_shared<std::atomic<int>>(0);
        g_decode_done_by_buffer.insert_or_assign(owned.get(), done);
        const size_t source_bytes = bytes.size();
        TextureDecodePool::instance().submit(
            [b = std::move(bytes), owned, mips, w, h, resolved, cache_path, done, worker_allocate,
             pixel_bytes, mip_bytes]() mutable {
                if (worker_allocate) {
                    try {
                        owned->resize(pixel_bytes);
                        mips->resize(mip_bytes);
                    } catch (...) {
                        {
                            std::lock_guard<std::mutex> lock(g_decode_fail_mu);
                            if (!g_texture_allocation_error)
                                g_texture_allocation_error = std::current_exception();
                        }
                        done->store(-1, std::memory_order_release);
                        done->notify_all();
                        return;
                    }
                }
                decode_job(std::move(b), owned, mips, w, h, resolved, cache_path);
                done->store(1, std::memory_order_release);
                done->notify_all();
            },
            source_bytes);
    }
    return {owned, mips};
}
} // namespace

bool prefetch_skipped_texture(size_t index) {
    const auto skipped = g_skipped_texture_sources.find(int(index));
    if (skipped == g_skipped_texture_sources.end()) return true;
    const std::string resolved = skipped->second;
    const std::string content = g_texture_reg.at(index).content;
    std::vector<uint8_t> bytes;
    ovgl::detail::UsdzArchiveCache archives;
    if (!read_texture_bytes(resolved, archives, nullptr, bytes)) return false;
    if (content_digest(bytes) != content) {
        g_err = "texture changed during the scene build: " + resolved;
        return false;
    }
    const int w = g_textures[index].width, h = g_textures[index].height;
    ++g_texture_decodes;
    auto [pixels, mips] = queue_decode(std::move(bytes), w, h, resolved, content);
    // Every slot of this content that skipped its decode shares the result.
    for (auto slot = g_skipped_texture_sources.begin(); slot != g_skipped_texture_sources.end();) {
        if (g_texture_reg[size_t(slot->first)].content != content) {
            ++slot;
            continue;
        }
        g_texture_pixels[size_t(slot->first)] = pixels;
        g_texture_mips[size_t(slot->first)] = mips;
        slot = g_skipped_texture_sources.erase(slot);
    }
    for (auto &[key, memo] : g_texture_decode_memo)
        if (memo.content == content && memo.pixels.expired())
            memo = TextureDecodeMemoEntry{pixels, mips, w, h, content};
    return true;
}

bool wait_texture_decode(size_t index) {
    if (index >= g_texture_pixels.size() || !prefetch_skipped_texture(index)) return false;
    const auto found = g_decode_done_by_buffer.find(g_texture_pixels[index].get());
    if (found != g_decode_done_by_buffer.end()) {
        found->second->wait(0, std::memory_order_acquire);
        if (found->second->load(std::memory_order_acquire) < 0) return false;
    }
    {
        std::lock_guard<std::mutex> lock(g_decode_fail_mu);
        for (const std::string &failure : g_decode_failures)
            /* logging: allow printf - Carb-free OpenGL provider diagnostics have no internal
             * logging dependency. */
            std::fprintf(stderr, "[ovgl] texture decode failed (filled white): %s\n",
                         failure.c_str());
        g_decode_failures.clear();
    }
    publish_texture_storage(index);
    return g_texture_pixels[index] != nullptr;
}

void release_texture_storage(size_t index) {
    if (index >= g_texture_pixels.size() || !g_texture_pixels[index]) return;
    const auto *buffer = g_texture_pixels[index].get();
    // A later allocation may reuse this address: its completion flag must not outlive it.
    g_decode_done_by_buffer.erase(buffer);
    for (size_t slot = 0; slot < g_texture_pixels.size(); ++slot)
        if (g_texture_pixels[slot].get() == buffer) {
            g_texture_pixels[slot].reset();
            g_texture_mips[slot].reset();
            publish_texture_storage(slot);
        }
}

int find_or_add_texture(const std::string& resolved, bool srgb,
                        ovgl::detail::UsdzArchiveCache& archive_cache, bool normal_map,
                        ovgl::detail::AssetReadBatch* asset_reads,
                        [[maybe_unused]] bool defer){
    if (resolved.empty()) return -1;
    const std::string binding_key=texture_binding_key(resolved,srgb);
#ifdef OVR_BUILD_MDL
    if((g_deferred_texture_capture || defer) &&
       (resolved.find("<UDIM>")==std::string::npos || (g_deferred_texture_capture && g_minimal_materials))) {
        // This private registration cannot shadow an ordinary material which
        // references the same file later in the collection. Bindings keep
        // their own requested color space while only tiny defaults are live.
        const std::string key="ovr-deferred:"+std::to_string(srgb)+":"+
            std::to_string(normal_map)+":"+resolved;
        if(auto old=g_texture_index.find(texture_binding_key(key,srgb));old!=g_texture_index.end())
            return old->second;
        auto pixel=std::make_shared<std::vector<uint8_t>>(4,255);
        if(normal_map) {(*pixel)[0]=128;(*pixel)[1]=128;}
        const int index=register_texture(key,srgb,std::move(pixel),
            std::make_shared<std::vector<uint8_t>>(),1,1,{});
        g_deferred_material_textures.push_back(
            {uint32_t(index),resolved,srgb,max_texture_size()});
        return index;
    }
#endif
    if(resolved.find("<UDIM>")!=std::string::npos) {
        std::string concrete;
        if(!ovgl::detail::expand_udim(resolved,1001,concrete,g_udim_error)) return -1;
        const auto role=normal_map ? ovgl::detail::UdimRole::Normal :
            srgb ? ovgl::detail::UdimRole::Color : ovgl::detail::UdimRole::Data;
        const std::string key=resolved+"\n"+std::to_string(int(role))+":"+(srgb ? "sRGB" : "raw");
        const auto cached_udim=g_udim_index.find(key);
        if(cached_udim!=g_udim_index.end()) return cached_udim->second;
        if(g_pending_udim.empty()) g_udim_deadline=ovgl::detail::UdimClock::now()+
            std::chrono::milliseconds(ovgl::detail::kUdimSceneTimeoutMs);
        // Reserve an index, but never hand an incomplete set to the upload pump.
        // Triangle/subset/native-instance coverage is known only after extraction.
        const int index=int(g_textures.size());
        g_textures.emplace_back();
        g_texture_pixels.push_back(std::make_shared<std::vector<uint8_t>>());
        g_texture_mips.push_back(std::make_shared<std::vector<uint8_t>>());
        g_texture_reg.push_back(TextureRegistration{{},1});
        g_pending_udim.emplace(index,PendingUdim{resolved,role,srgb,{}});
        g_udim_index.emplace(key,index);
        return index;
    }
    auto cached = g_texture_index.find(binding_key);
    if (cached != g_texture_index.end()) {
        return cached->second;
    }

    /* Decode memo: an unchanged file (same resolved path, same size + mtime)
     * reuses the pixels decoded by an earlier build. Keyed by path AND file
     * identity so replacing the file's contents in place misses and decodes.
     * Carries the source digest, so this hit still joins the content dedup
     * without re-reading the file. Its pixels are already capped. */
    const std::string& local_path = resolved;
    const bool cpu_mips = cpu_texture_mips();
    const std::string identity = texture_file_identity(local_path);
    const std::string memo_key = identity.empty() ? std::string()
                                                  : resolved + "|" + identity +
                                                    (cpu_mips ? "" : "|level0");
    if (!memo_key.empty()) {
        auto memo = g_texture_decode_memo.find(memo_key);
        if (memo != g_texture_decode_memo.end()) {
            auto pixels = memo->second.pixels.lock();
            auto mips = memo->second.mips.lock();
            if (pixels && mips)
                return register_texture(resolved, srgb, std::move(pixels),
                                        std::move(mips), memo->second.width,
                                        memo->second.height, memo->second.content);
            // The renderer released these pixels after uploading them: register the image without
            // decoding it.
            if (g_resident_texture_identities.contains(
                    texture_decode_identity(memo->second.content)))
                return register_texture(resolved, srgb, nullptr, nullptr, memo->second.width,
                                        memo->second.height, memo->second.content);
            g_texture_decode_memo.erase(memo);
        }
    }

    /* Source bytes first, digest second, decode LAST -- see the block comment on
     * g_texture_content_index. The packaged branch already had to materialize
     * the bytes; the plain-file branch now does too, replacing stbi_load()'s own
     * stdio read rather than adding one. */
    std::vector<uint8_t> bytes;
    if (!read_texture_bytes(local_path, archive_cache, asset_reads, bytes)) {
        g_texture_index[binding_key] = -1;   /* negative-cache: do not retry every rebuild */
        return -1;
    }
    if (bytes.empty() || bytes.size() > static_cast<size_t>(std::numeric_limits<int>::max())) {
        /* stbi would reject this anyway, but reaching it with an empty vector
         * means hashing and decoding from a possibly-null data() pointer. */
        g_err = "texture is empty: " + resolved;
        g_texture_index[binding_key] = -1;
        return -1;
    }
    /* USDZ note: this hashes the EXTRACTED MEMBER bytes, not the package path --
     * the same image shipped inside two .usdz packages still merges. */
    const std::string content = content_digest(bytes);

    /* Same bytes, same colour space, already registered this build: no read of
     * the twin, no decode, no second GL texture. The pixels adopted here were
     * capped by whichever registration decoded them. */
    const int exact = find_content_entry(content, srgb, /*exact=*/true);
    if (exact >= 0) {
        ++g_texture_reg[(size_t)exact].paths;
        g_texture_index[binding_key] = exact;
        if (!memo_key.empty())
            g_texture_decode_memo[memo_key] =
                TextureDecodeMemoEntry{ g_texture_pixels[(size_t)exact],
                                        g_texture_mips[(size_t)exact],
                                        g_textures[(size_t)exact].width,
                                        g_textures[(size_t)exact].height,
                                        content };
        return exact;
    }
    /* Same bytes under the OTHER colour space: reuse the decode, take a second
     * GL texture for the differing internal format. */
    const int sibling = find_content_entry(content, srgb, /*exact=*/false);
    if (sibling >= 0) {
        const int index = register_texture(resolved, srgb, g_texture_pixels[(size_t)sibling],
                                           g_texture_mips[(size_t)sibling],
                                           g_textures[(size_t)sibling].width,
                                           g_textures[(size_t)sibling].height, content);
        if (!memo_key.empty())
            g_texture_decode_memo[memo_key] =
                TextureDecodeMemoEntry{ g_texture_pixels[(size_t)index],
                                        g_texture_mips[(size_t)index],
                                        g_textures[(size_t)index].width,
                                        g_textures[(size_t)index].height,
                                        content };
        return index;
    }

    /* Header only: dimensions without the body decode. A file stbi cannot even
     * parse a header from keeps the pre-parallel semantics: hard failure,
     * negative-cached, no slot registered. */
    int w = 0, h = 0;
    if (!ovgl_image_layout(bytes.data(), bytes.size(), 4u, &w, &h)) {
        g_err = "texture decode failed: " + resolved;
        g_texture_index[binding_key] = -1;   /* negative-cache: do not retry every rebuild */
        return -1;
    }

    // The renderer holds these pixels on the GPU and released its copy: register the image without
    // decoding it.
    if (g_resident_texture_identities.contains(texture_decode_identity(content))) {
        capped_dims(&w, &h, max_texture_size());
        if (!memo_key.empty())
            g_texture_decode_memo[memo_key] = TextureDecodeMemoEntry{{}, {}, w, h, content};
        return register_texture(resolved, srgb, nullptr, nullptr, w, h, content);
    }
    /* The cap decision is made HERE -- before BOTH the memo store and the
     * content index -- so every later sharer of this digest, whether it arrives
     * through the memo or through find_content_entry, gets the one capped
     * result. The cap is deliberately absent from the content key: it is a pure
     * function of (w, h, the process-static cap), so equal source bytes are
     * already guaranteed the same decision, and keying on it would only split
     * entries that are in fact identical. Shared vector objects are stable;
     * queued allocation/decode finishes before their data pointers publish. */
    capped_dims(&w, &h, max_texture_size());
    // Beyond the build's decode window, register the image without decoding it: its consumer
    // decodes it later (ovgl_scene_prefetch_texture), a few at a time, instead of holding every
    // decoded image at once.
    const size_t decoded_bytes = size_t(w) * size_t(h) * 4 + (cpu_mips ? mip_chain_bytes(w, h) : 0);
    if (g_texture_decode_window && !content.empty() &&
        g_texture_decode_window_used + decoded_bytes > g_texture_decode_window) {
        if (!memo_key.empty())
            g_texture_decode_memo[memo_key] = TextureDecodeMemoEntry{{}, {}, w, h, content};
        return register_texture(resolved, srgb, nullptr, nullptr, w, h, content);
    }
    g_texture_decode_window_used += decoded_bytes;
    ++g_texture_decodes;
    auto [owned, mips] = queue_decode(std::move(bytes), w, h, resolved, content);
    if (!memo_key.empty())
        g_texture_decode_memo[memo_key] =
            TextureDecodeMemoEntry{ owned, mips, w, h, content };
    return register_texture(resolved, srgb, owned, mips, w, h, content);
}

int register_linear_texture(const std::string& key, const std::vector<float>& rgba, int w, int h){
    if(w<=0 || h<=0 || rgba.size()<size_t(w)*size_t(h)*4) return -1;
    if(auto old=g_texture_index.find(texture_binding_key(key,false));old!=g_texture_index.end())
        return old->second;
    auto pixels=std::make_shared<std::vector<uint8_t>>(size_t(w)*size_t(h)*4);
    for(size_t i=0;i<pixels->size();++i)
        (*pixels)[i]=uint8_t(std::clamp(rgba[i],0.f,1.f)*255.f+.5f);
    auto mips=std::make_shared<std::vector<uint8_t>>(mip_chain_bytes(w,h));
    if(!mips->empty()) build_mip_chain(pixels->data(),w,h,mips->data());
    const int index=register_texture(key,false,std::move(pixels),std::move(mips),w,h,{});
    g_texture_index[texture_binding_key(key,false)]=index;
    return index;
}

} // namespace ovr::provider::collection
