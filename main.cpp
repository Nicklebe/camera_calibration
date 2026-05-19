#include <filesystem>
#include <iostream>
#include <opencv2/opencv.hpp>
#include <string>
#include <vector>

using namespace std;
namespace fs = std::filesystem;

struct Config {
  string mode;
  cv::Size boardSize;
  float cellWidthMm;
  float cellHeightMm;
  string imagesGlob;
};

static bool loadConfig(const string &path, Config &cfg) {
  cv::FileStorage fs(path, cv::FileStorage::READ | cv::FileStorage::FORMAT_JSON);
  if (!fs.isOpened()) {
    cerr << "Failed to open config: " << path << endl;
    return false;
  }

  string mode;
  int boardWidth = 0;
  int boardHeight = 0;
  float cellWidthMm = 0.0f;
  float cellHeightMm = 0.0f;
  string imagesGlob;

  fs["mode"] >> mode;
  fs["board_width"] >> boardWidth;
  fs["board_height"] >> boardHeight;
  fs["cell_width_mm"] >> cellWidthMm;
  fs["cell_height_mm"] >> cellHeightMm;
  fs["images_glob"] >> imagesGlob;
  fs.release();

  if (mode != "pinhole" && mode != "fisheye") {
    cerr << "config mode must be \"pinhole\" or \"fisheye\", got: " << mode
         << endl;
    return false;
  }
  if (boardWidth < 2 || boardHeight < 2) {
    cerr << "board_width and board_height must be >= 2" << endl;
    return false;
  }
  if (cellWidthMm <= 0.0f || cellHeightMm <= 0.0f) {
    cerr << "cell_width_mm and cell_height_mm must be > 0" << endl;
    return false;
  }
  if (imagesGlob.empty()) {
    cerr << "images_glob must not be empty" << endl;
    return false;
  }

  cfg.mode = mode;
  cfg.boardSize = cv::Size(boardWidth, boardHeight);
  cfg.cellWidthMm = cellWidthMm;
  cfg.cellHeightMm = cellHeightMm;
  cfg.imagesGlob = imagesGlob;
  return true;
}

// Project root = parent of bin/ (directory containing this executable).
static fs::path projectRoot() {
#if defined(__linux__)
  return fs::canonical("/proc/self/exe").parent_path().parent_path();
#else
  return fs::current_path();
#endif
}

static string resolvePath(const fs::path &root, const string &path) {
  fs::path p(path);
  if (p.is_absolute()) {
    return p.string();
  }
  return (root / p).lexically_normal().string();
}

static vector<cv::Point3f> makeObjectPoints(const cv::Size &boardSize,
                                            float cellWidthMm,
                                            float cellHeightMm) {
  const float cellWidthM = cellWidthMm / 1000.0f;
  const float cellHeightM = cellHeightMm / 1000.0f;

  vector<cv::Point3f> obj;
  obj.reserve(boardSize.width * boardSize.height);
  for (int y = 0; y < boardSize.height; ++y) {
    for (int x = 0; x < boardSize.width; ++x) {
      obj.emplace_back(x * cellWidthM, y * cellHeightM, 0.0f);
    }
  }
  return obj;
}

static bool saveResult(const string &path, const Config &cfg, double rms,
                       int imageCount, const cv::Mat &K, const cv::Mat &D) {
  cv::FileStorage fs(path, cv::FileStorage::WRITE);
  if (!fs.isOpened()) {
    cerr << "Failed to write result: " << path << endl;
    return false;
  }

  fs << "mode" << cfg.mode;
  fs << "rms" << rms;
  fs << "board_width" << cfg.boardSize.width;
  fs << "board_height" << cfg.boardSize.height;
  fs << "cell_width_mm" << cfg.cellWidthMm;
  fs << "cell_height_mm" << cfg.cellHeightMm;
  fs << "image_count" << imageCount;
  fs << "K" << K;
  fs << "D" << D;
  fs.release();
  return true;
}

int main() {
  const fs::path root = projectRoot();
  const string configPath = resolvePath(root, "config.json");
  const string resultPath = resolvePath(root, "testdata/result.yaml");

  Config cfg;
  if (!loadConfig(configPath, cfg)) {
    return 1;
  }

  const vector<cv::Point3f> obj =
      makeObjectPoints(cfg.boardSize, cfg.cellWidthMm, cfg.cellHeightMm);

  vector<vector<cv::Point3f>> objectPoints;
  vector<vector<cv::Point2f>> imagePoints;

  const string imagesGlob = resolvePath(root, cfg.imagesGlob);
  vector<cv::String> images;
  cv::glob(imagesGlob, images);

  if (images.empty()) {
    cerr << "No images matched: " << imagesGlob << endl;
    return 1;
  }

  cv::Size imageSize;
  const cv::TermCriteria subpixCriteria(
      cv::TermCriteria::EPS + cv::TermCriteria::COUNT, 30, 0.001);

  for (const auto &path : images) {
    cv::Mat img = cv::imread(path, cv::IMREAD_GRAYSCALE);
    if (img.empty()) {
      cerr << "Skipped (unreadable): " << path << endl;
      continue;
    }

    imageSize = img.size();
    vector<cv::Point2f> corners;
    bool found = cv::findChessboardCorners(img, cfg.boardSize, corners);
    if (!found) {
      cerr << "Skipped (no board): " << path << endl;
      continue;
    }

    cv::cornerSubPix(img, corners, cv::Size(11, 11), cv::Size(-1, -1),
                     subpixCriteria);

    imagePoints.push_back(corners);
    objectPoints.push_back(obj);
    cout << "Detected: " << path << endl;
  }

  const int minViews = (cfg.mode == "fisheye") ? 10 : 3;
  if (static_cast<int>(imagePoints.size()) < minViews) {
    cerr << "Need at least " << minViews << " valid views, got "
         << imagePoints.size() << endl;
    return 1;
  }

  cv::Mat K = cv::Mat::eye(3, 3, CV_64F);
  cv::Mat D;
  double rms = 0.0;

  if (cfg.mode == "pinhole") {
    D = cv::Mat::zeros(1, 5, CV_64F);
    vector<cv::Mat> rvecs, tvecs;
    rms = cv::calibrateCamera(objectPoints, imagePoints, imageSize, K, D, rvecs,
                              tvecs);
  } else {
    D = cv::Mat::zeros(4, 1, CV_64F);
    vector<cv::Mat> rvecs, tvecs;
    const int flags = cv::fisheye::CALIB_RECOMPUTE_EXTRINSIC |
                      cv::fisheye::CALIB_CHECK_COND;
    rms = cv::fisheye::calibrate(objectPoints, imagePoints, imageSize, K, D,
                                 rvecs, tvecs, flags);
  }

  if (!saveResult(resultPath, cfg, rms,
                  static_cast<int>(imagePoints.size()), K, D)) {
    return 1;
  }

  cout << "Mode: " << cfg.mode << endl;
  cout << "Valid views: " << imagePoints.size() << endl;
  cout << "RMS error: " << rms << endl;
  cout << "K = \n" << K << endl;
  cout << "D = \n" << D << endl;
  cout << "Saved: " << resultPath << endl;

  return 0;
}
