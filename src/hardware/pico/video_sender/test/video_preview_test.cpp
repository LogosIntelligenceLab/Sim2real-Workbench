#include "video/preview.hpp"
#include <iostream>
#include <stdexcept>

void require(bool ok,const char* message) {if(!ok) throw std::runtime_error(message);}
int main() {
  try {
    cv::setNumThreads(1);
    cv::Mat image(800,1856,CV_8UC3);
    // Different left/right eyes ensure preview resizing preserves stereo layout.
    image(cv::Rect(0,0,928,800)).setTo(cv::Scalar(10,20,230));
    image(cv::Rect(928,0,928,800)).setTo(cv::Scalar(220,30,10));
    std::vector<uint8_t> original;
    cv::imencode(".jpg",image,original,{cv::IMWRITE_JPEG_QUALITY,95});
    const auto saved=original;
    require(video::preview_jpeg(original,0,70)==original,"disabled preview must retain original bytes");
    auto bytes=video::preview_jpeg(original,1280,70);
    auto size=video::jpeg_size(bytes);
    require(size.width==1280&&size.height==552,"preview must preserve full stereo aspect ratio");
    auto decoded=cv::imdecode(bytes,cv::IMREAD_COLOR);
    require(!decoded.empty(),"output must be a decodable JPEG");
    require(decoded.at<cv::Vec3b>(100,100)[2]>200&&decoded.at<cv::Vec3b>(100,1000)[0]>200,
            "left/right eye order must survive resizing");
    require(original==saved,"camera JPEG must remain unchanged");
    require(bytes.size()<original.size(),"lower resolution and quality should reduce this preview payload");
    auto wrist=video::preview_jpeg(bytes,640,65);
    require(video::jpeg_size(wrist).width==640,"wrist preview width cap");
    require(video::jpeg_size(video::preview_jpeg(wrist,1280,70)).width==640,"preview must not upscale");
    bool rejected=false;
    try {video::preview_jpeg({0xff,0xd8,0xff,0xd9},640,70);}catch(const std::exception&){rejected=true;}
    require(rejected,"invalid JPEG must fail without publishing corrupt preview");
    std::cout<<"preview: stereo layout, dimensions, decodable JPEG, camera preservation, bandwidth and invalid data passed\n";
  }catch(const std::exception& e){std::cerr<<e.what()<<'\n';return 1;}
}
