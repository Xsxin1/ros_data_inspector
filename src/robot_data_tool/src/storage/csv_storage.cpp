#include "robot_data_tool/storage/csv_storage.hpp"

#include <fstream>
#include <sstream>

namespace robot_data_tool {

bool CsvStorage::save(const std::string &file_path,
                      const std::vector<DataPoint> &points,
                      std::string &error) const {
  std::ofstream ofs(file_path);
  if (!ofs.is_open()) {
    error = "无法打开 CSV 文件进行写入: " + file_path;
    return false;
  }

  ofs << "timestamp_ns,topic_name,field_path,value\n";
  for (const auto &p : points) {
    ofs << p.timestamp_ns << ',' << p.topic_name << ',' << p.field_path << ','
        << p.value << '\n';
  }
  return true;
}

bool CsvStorage::load(const std::string &file_path,
                      std::vector<DataPoint> &points,
                      std::string &error) const {
  std::ifstream ifs(file_path);
  if (!ifs.is_open()) {
    error = "无法打开 CSV 文件进行读取: " + file_path;
    return false;
  }

  points.clear();
  std::string line;
  std::getline(ifs, line); // header
  while (std::getline(ifs, line)) {
    if (line.empty()) {
      continue;
    }
    std::stringstream ss(line);
    std::string token;
    DataPoint p;

    std::getline(ss, token, ',');
    p.timestamp_ns = std::stoll(token);
    std::getline(ss, p.topic_name, ',');
    std::getline(ss, p.field_path, ',');
    std::getline(ss, token, ',');
    p.value = std::stod(token);
    points.push_back(p);
  }
  return true;
}

} // namespace robot_data_tool
