#include "robot_data_tool/storage/json_storage.hpp"

#include <fstream>

#include <QJsonArray>
#include <QJsonDocument>
#include <QJsonObject>

namespace robot_data_tool {

bool JsonStorage::save(const std::string &file_path,
                       const std::vector<DataPoint> &points,
                       std::string &error) const {
  QJsonArray arr;
  for (const auto &p : points) {
    QJsonObject obj;
    obj["timestamp_ns"] = QString::number(p.timestamp_ns);
    obj["topic_name"] = QString::fromStdString(p.topic_name);
    obj["field_path"] = QString::fromStdString(p.field_path);
    obj["value"] = p.value;
    arr.push_back(obj);
  }

  QJsonObject root;
  root["data"] = arr;
  const QJsonDocument doc(root);

  std::ofstream ofs(file_path);
  if (!ofs.is_open()) {
    error = "无法打开 JSON 文件进行写入: " + file_path;
    return false;
  }
  ofs << doc.toJson(QJsonDocument::Indented).toStdString();
  return true;
}

bool JsonStorage::load(const std::string &file_path,
                       std::vector<DataPoint> &points,
                       std::string &error) const {
  std::ifstream ifs(file_path);
  if (!ifs.is_open()) {
    error = "无法打开 JSON 文件进行读取: " + file_path;
    return false;
  }

  const std::string content((std::istreambuf_iterator<char>(ifs)),
                            std::istreambuf_iterator<char>());
  const QJsonDocument doc =
      QJsonDocument::fromJson(QByteArray::fromStdString(content));
  if (!doc.isObject()) {
    error = "JSON 格式错误: 顶层不是对象";
    return false;
  }

  const QJsonArray arr = doc.object().value("data").toArray();
  points.clear();
  points.reserve(static_cast<std::size_t>(arr.size()));

  for (const auto &item : arr) {
    if (!item.isObject()) {
      continue;
    }
    const auto obj = item.toObject();
    DataPoint p;
    p.timestamp_ns = obj.value("timestamp_ns").toString().toLongLong();
    p.topic_name = obj.value("topic_name").toString().toStdString();
    p.field_path = obj.value("field_path").toString().toStdString();
    p.value = obj.value("value").toDouble();
    points.push_back(p);
  }
  return true;
}

} // namespace robot_data_tool
