#include "movin_clip.hpp"

#include <hdf5.h>
#include <hdf5_hl.h>
#include <openssl/evp.h>
#include <zlib.h>

#include <algorithm>
#include <array>
#include <cmath>
#include <cstdio>
#include <cstring>
#include <fstream>
#include <limits>
#include <stdexcept>
#include <string_view>
#include <vector>

namespace lidar_viewer {
namespace {

constexpr std::size_t kMaxImageBytes = 128 * 1024 * 1024;
constexpr std::size_t kMaxFrameCount = 1000000;
constexpr std::size_t kMaxPointsPerFrame = 1000000;
constexpr std::size_t kChunkSize = 64 * 1024;
constexpr std::size_t kBytesPerXyziPoint = 16;

void CheckCanceled(const std::function<bool()> & keep_running) {
  if (!keep_running()) throw std::runtime_error("Download canceled");
}

class Inflater {
public:
  Inflater() {
    if (inflateInit2(&stream, -MAX_WBITS) != Z_OK)
      throw std::runtime_error("Cannot initialize MOVIN decompression");
  }
  ~Inflater() { inflateEnd(&stream); }
  Inflater(const Inflater &) = delete;
  Inflater & operator=(const Inflater &) = delete;

  z_stream stream{};
};

std::vector<unsigned char> InflateImage(const std::filesystem::path & path, std::size_t expected_size,
    const std::function<bool()> & keep_running) {
  std::ifstream input(path, std::ios::binary);
  if (!input) throw std::runtime_error("Cannot open compressed MOVIN data");

  // Leave one extra byte to detect overflow and let inflate consume the end marker.
  std::vector<unsigned char> image(expected_size + 1);
  std::array<unsigned char, kChunkSize> chunk{};
  Inflater inflater;
  auto & stream = inflater.stream;
  for (;;) {
    CheckCanceled(keep_running);
    if (stream.avail_in == 0 && !input.eof()) {
      input.read(reinterpret_cast<char *>(chunk.data()), chunk.size());
      if (input.bad()) throw std::runtime_error("Cannot read compressed MOVIN data");
      stream.next_in = chunk.data();
      stream.avail_in = static_cast<uInt>(input.gcount());
    }

    const auto output_offset = static_cast<std::size_t>(stream.total_out);
    stream.next_out = image.data() + output_offset;
    stream.avail_out = static_cast<uInt>(std::min(kChunkSize, image.size() - output_offset));
    const auto result = inflate(&stream, Z_NO_FLUSH);
    if (stream.total_out > expected_size)
      throw std::runtime_error("MOVIN HDF5 exceeds its pinned size");
    if (result == Z_STREAM_END) break;
    if (result != Z_OK) throw std::runtime_error("Invalid or incomplete compressed MOVIN data");
  }

  if (stream.total_out != expected_size)
    throw std::runtime_error("MOVIN HDF5 size does not match the catalog");
  if (stream.avail_in || input.peek() != std::char_traits<char>::eof() || input.bad())
    throw std::runtime_error("Unexpected bytes after the compressed MOVIN member");
  image.resize(expected_size);
  return image;
}

void VerifyImage(const std::vector<unsigned char> & image, std::string_view expected_sha256) {
  std::array<unsigned char, 32> digest{};
  unsigned int digest_size = 0;
  if (EVP_Digest(image.data(), image.size(), digest.data(), &digest_size, EVP_sha256(), nullptr) != 1 ||
      digest_size != digest.size())
    throw std::runtime_error("Cannot compute MOVIN HDF5 checksum");

  constexpr std::string_view digits = "0123456789abcdef";
  std::array<char, 64> hex{};
  for (std::size_t index = 0; index < digest.size(); ++index) {
    hex[index * 2] = digits[digest[index] >> 4];
    hex[index * 2 + 1] = digits[digest[index] & 15];
  }
  if (std::string_view(hex.data(), hex.size()) != expected_sha256)
    throw std::runtime_error("MOVIN HDF5 checksum does not match the catalog");
}

template <herr_t (*Close)(hid_t)>
class Hdf5Handle {
public:
  explicit Hdf5Handle(hid_t handle) : id(handle) {}
  ~Hdf5Handle() { if (id >= 0) Close(id); }
  Hdf5Handle(const Hdf5Handle &) = delete;
  Hdf5Handle & operator=(const Hdf5Handle &) = delete;

  const hid_t id;
};

void EncodeFloat(float value, unsigned char * output) {
  static_assert(sizeof(float) == 4 && std::numeric_limits<float>::is_iec559,
    "MOVIN conversion requires IEEE-754 binary32 floats");
  std::uint32_t bits;
  std::memcpy(&bits, &value, sizeof(bits));
  for (std::size_t byte = 0; byte < sizeof(bits); ++byte)
    output[byte] = static_cast<unsigned char>(bits >> (8 * byte));
}

void WriteFrame(hid_t file, std::size_t frame, const ExampleFile & member, const std::filesystem::path & stage,
    std::vector<float> & xyz, std::vector<unsigned char> & xyzi) {
  if (!member.name || !*member.name) throw std::runtime_error("Missing MOVIN output member name");
  const auto filename = std::filesystem::u8path(member.name);
  if (filename != filename.filename() || filename.extension() != ".bin")
    throw std::runtime_error("Invalid MOVIN output member name");

  std::array<char, 32> dataset_path{};
  std::snprintf(dataset_path.data(), dataset_path.size(), "/frame-%06zu/pointcloud", frame);
  const Hdf5Handle<H5Dclose> dataset(H5Dopen2(file, dataset_path.data(), H5P_DEFAULT));
  if (dataset.id < 0) throw std::runtime_error("MOVIN recording is missing a clip frame");
  const Hdf5Handle<H5Sclose> dataspace(H5Dget_space(dataset.id));
  const Hdf5Handle<H5Tclose> datatype(H5Dget_type(dataset.id));
  std::array<hsize_t, 2> dimensions{};
  if (dataspace.id < 0 || datatype.id < 0 || H5Tget_class(datatype.id) != H5T_FLOAT ||
      H5Sget_simple_extent_ndims(dataspace.id) != 2 ||
      H5Sget_simple_extent_dims(dataspace.id, dimensions.data(), nullptr) != 2 ||
      dimensions[0] == 0 || dimensions[0] > kMaxPointsPerFrame || dimensions[1] != 3 ||
      dimensions[0] * kBytesPerXyziPoint != member.bytes)
    throw std::runtime_error("MOVIN point cloud shape does not match the catalog");

  const auto rows = static_cast<std::size_t>(dimensions[0]);
  xyz.resize(rows * 3);
  if (H5Dread(dataset.id, H5T_NATIVE_FLOAT, H5S_ALL, H5S_ALL, H5P_DEFAULT, xyz.data()) < 0)
    throw std::runtime_error("Cannot read MOVIN point cloud");

  xyzi.resize(rows * kBytesPerXyziPoint);
  for (std::size_t row = 0; row < rows; ++row) {
    const float * point = xyz.data() + row * 3;
    if (!std::isfinite(point[0]) || !std::isfinite(point[1]) || !std::isfinite(point[2]))
      throw std::runtime_error("MOVIN point cloud contains non-finite coordinates");
    auto * output = xyzi.data() + row * kBytesPerXyziPoint;
    // Match the dataset authors' Z-up visualization convention.
    EncodeFloat(point[0], output);
    EncodeFloat(-point[2], output + 4);
    EncodeFloat(point[1], output + 8);
    EncodeFloat(0.0f, output + 12);
  }

  std::ofstream output(stage / filename, std::ios::binary);
  if (!output) throw std::runtime_error("Cannot create converted MOVIN frame");
  output.write(reinterpret_cast<const char *>(xyzi.data()), static_cast<std::streamsize>(xyzi.size()));
  output.close();
  if (!output) throw std::runtime_error("Cannot save converted MOVIN frame");
}

}  // namespace

void ConvertMovinClip(const std::filesystem::path & compressed, const std::filesystem::path & stage,
    std::uint64_t hdf5_size, const char * hdf5_sha256, std::size_t first_frame,
    const ExampleFile * members, std::size_t count, const std::function<bool()> & keep_running) {
  if (hdf5_size == 0 || hdf5_size > kMaxImageBytes || !hdf5_sha256 ||
      std::string_view(hdf5_sha256).size() != 64 || !members || count == 0 ||
      first_frame >= kMaxFrameCount || count > kMaxFrameCount - first_frame)
    throw std::runtime_error("Invalid MOVIN clip manifest");

  CheckCanceled(keep_running);
  auto image = InflateImage(compressed, static_cast<std::size_t>(hdf5_size), keep_running);
  VerifyImage(image, hdf5_sha256);
  CheckCanceled(keep_running);

  // Keep the verified image alive until HDF5 closes the read-only handle.
  const Hdf5Handle<H5Fclose> file(H5LTopen_file_image(image.data(), image.size(),
    H5LT_FILE_IMAGE_DONT_COPY | H5LT_FILE_IMAGE_DONT_RELEASE));
  if (file.id < 0) throw std::runtime_error("Cannot open verified MOVIN HDF5 data");

  std::vector<float> xyz;
  std::vector<unsigned char> xyzi;
  for (std::size_t index = 0; index < count; ++index) {
    CheckCanceled(keep_running);
    WriteFrame(file.id, first_frame + index, members[index], stage, xyz, xyzi);
  }
  CheckCanceled(keep_running);
}

}  // namespace lidar_viewer
