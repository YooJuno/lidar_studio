#include "runtime_archive.hpp"
#include <archive.h>
#include <archive_entry.h>
#include <array>
#include <cstdint>
#include <fstream>
#include <memory>
#include <stdexcept>
#include <string>
#include <vector>

namespace lidar_viewer::inference {
namespace {
namespace fs=std::filesystem;
fs::path Inside(const fs::path & root,const fs::path & path) {
  const auto absolute=(root/path).lexically_normal();
  const auto relative=absolute.lexically_relative(root);
  if(relative.empty() || relative.is_absolute() || *relative.begin()=="..")
    throw std::runtime_error("Runtime archive path escapes its extraction folder");
  return absolute;
}
}
void ExtractRuntimeArchive(const fs::path & path,const fs::path & directory,const std::function<void()> & check) {
  const auto root=fs::absolute(directory).lexically_normal();
  std::unique_ptr<struct archive,decltype(&archive_read_free)> reader(archive_read_new(),archive_read_free);
  if(!reader) throw std::runtime_error("Cannot create runtime archive reader");
  archive_read_support_filter_gzip(reader.get());archive_read_support_format_tar(reader.get());
#ifdef _WIN32
  const auto opened=archive_read_open_filename_w(reader.get(),path.c_str(),65536);
#else
  const auto opened=archive_read_open_filename(reader.get(),path.c_str(),65536);
#endif
  const auto failed=[&] {
    const char * message=archive_error_string(reader.get());
    return std::runtime_error(message ? message : "Cannot read private runtime archive");
  };
  if(opened!=ARCHIVE_OK) throw failed();
  struct Link {fs::path path,target;bool symbolic;};
  std::vector<Link> links;std::array<char,65536> block{};
  std::uint64_t bytes=0;std::size_t entries=0;
  struct archive_entry * entry=nullptr;
  while(true) {
    check();const auto status=archive_read_next_header(reader.get(),&entry);
    if(status==ARCHIVE_EOF) break;
    if(status!=ARCHIVE_OK) throw failed();
    if(++entries>100000) throw std::runtime_error("Runtime archive contains too many entries");
    const char * name=archive_entry_pathname_utf8(entry);
    if(!name) name=archive_entry_pathname(entry);
    if(!name || !*name) throw std::runtime_error("Runtime archive entry has no path");
    const auto output=Inside(root,fs::u8path(name));
    if(const char * link=archive_entry_symlink_utf8(entry)) {
      const auto target=fs::u8path(link);
      if(target.is_absolute()) throw std::runtime_error("Runtime symbolic link must be relative");
      Inside(root,output.parent_path()/target);
      links.push_back({output,target,true});continue;
    }
    if(const char * link=archive_entry_hardlink_utf8(entry)) {
      links.push_back({output,Inside(root,fs::u8path(link)),false});continue;
    }
    const auto type=archive_entry_filetype(entry);
    if(type==AE_IFDIR) {fs::create_directories(output);continue;}
    if(type!=AE_IFREG) throw std::runtime_error("Unsupported file type in runtime archive");
    const auto size=archive_entry_size(entry);
    if(size<0 || static_cast<std::uint64_t>(size)>1024*1024*1024-bytes)
      throw std::runtime_error("Runtime archive exceeds its size limit");
    bytes+=static_cast<std::uint64_t>(size);
    fs::create_directories(output.parent_path());std::ofstream file(output,std::ios::binary);
    if(!file) throw std::runtime_error("Cannot write private runtime file");
    std::int64_t written=0;
    while(true) {
      check();const auto count=archive_read_data(reader.get(),block.data(),block.size());
      if(count<0) throw failed();
      if(!count) break;
      written+=count;if(written>size) throw std::runtime_error("Runtime file exceeds its declared size");
      file.write(block.data(),static_cast<std::streamsize>(count));
      if(!file) throw std::runtime_error("Cannot write private runtime file");
    }
    file.close();if(!file || written!=size) throw std::runtime_error("Truncated private runtime file");
#ifndef _WIN32
    fs::permissions(output,static_cast<fs::perms>(archive_entry_perm(entry)),fs::perm_options::replace);
#endif
  }
  // Links are created after files, so no archive entry can redirect a write.
  for(const auto & link:links) {
    check();fs::create_directories(link.path.parent_path());
    if(link.symbolic) fs::create_symlink(link.target,link.path);
    else fs::create_hard_link(link.target,link.path);
  }
}
} // namespace lidar_viewer::inference
