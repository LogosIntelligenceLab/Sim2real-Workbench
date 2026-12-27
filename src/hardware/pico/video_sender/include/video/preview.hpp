#pragma once
#include "video/protocol.hpp"
#include <opencv2/imgcodecs.hpp>
#include <opencv2/imgproc.hpp>
#include <turbojpeg.h>
#include <cmath>
#include <memory>
#include <stdexcept>

namespace video {
struct PreviewCodec {
  tjhandle handle;
  explicit PreviewCodec(bool decode):handle(decode?tjInitDecompress():tjInitCompress()) {
    if(!handle) throw std::runtime_error("preview JPEG codec initialization failed");
  }
  ~PreviewCodec(){tjDestroy(handle);}
  PreviewCodec(const PreviewCodec&)=delete;
  PreviewCodec& operator=(const PreviewCodec&)=delete;
};
inline Size preview_size(Size source, int max_width) {
  if (!max_width || source.width <= max_width) return source;
  return {static_cast<uint16_t>(max_width),
          static_cast<uint16_t>(std::max(1, int(std::lround(double(source.height)*max_width/source.width))))};
}

// Preview encoding owns its output. Camera messages and recorder subscriptions
// retain the original JPEG; zero max_width preserves the existing wire bytes.
inline std::vector<uint8_t> preview_jpeg(const std::vector<uint8_t>& source,
                                         int max_width, int quality) {
  if (!max_width) return source;
  auto original=jpeg_size(source);
  auto size = preview_size(original, max_width);
  PreviewCodec decoder(true),encoder(false);
  int width=0,height=0,subsampling=0,colorspace=0;
  if(tjDecompressHeader3(decoder.handle,source.data(),source.size(),&width,&height,&subsampling,&colorspace))
    throw std::runtime_error("preview JPEG header decode failed");
  // Decode at the smallest supported IDCT scale that still covers the target.
  // Avoid decoding pixels which would immediately be discarded by resizing.
  tjscalingfactor scale{1,1};int count=0;
  auto* scales=tjGetScalingFactors(&count);
  for(int i=0;i<count;++i)
    if(scales[i].num<=scales[i].denom&&TJSCALED(width,scales[i])>=size.width&&
       TJSCALED(height,scales[i])>=size.height&&scales[i].num*scale.denom<scale.num*scales[i].denom)
      scale=scales[i];
  cv::Mat image(TJSCALED(height,scale),TJSCALED(width,scale),CV_8UC3);
  if(tjDecompress2(decoder.handle,source.data(),source.size(),image.data,image.cols,0,image.rows,
                   TJPF_BGR,TJFLAG_FASTDCT|TJFLAG_FASTUPSAMPLE))
    throw std::runtime_error("preview JPEG decode failed");
  if (image.cols != size.width || image.rows != size.height)
    // IDCT already downsamples; only a small final resize remains here.
    cv::resize(image, image, {size.width, size.height}, 0, 0, cv::INTER_LINEAR);
  unsigned char* buffer=nullptr;unsigned long length=0;
  int status=tjCompress2(encoder.handle,image.data,image.cols,0,image.rows,TJPF_BGR,
                         &buffer,&length,TJSAMP_420,quality,TJFLAG_FASTDCT);
  std::unique_ptr<unsigned char,decltype(&tjFree)> allocation(buffer,tjFree);
  if(status)
    throw std::runtime_error("preview JPEG encode failed");
  return {buffer,buffer+length};
}
}
