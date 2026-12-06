// Copyright (c) 2026, Garrett Brown
//
// Redistribution and use in source and binary forms, with or without
// modification, are permitted provided that the following conditions are met:
//
//    * Redistributions of source code must retain the above copyright
//      notice, this list of conditions and the following disclaimer.
//
//    * Redistributions in binary form must reproduce the above copyright
//      notice, this list of conditions and the following disclaimer in the
//      documentation and/or other materials provided with the distribution.
//
//    * Neither the name of the Willow Garage nor the names of its
//      contributors may be used to endorse or promote products derived from
//      this software without specific prior written permission.
//
// THIS SOFTWARE IS PROVIDED BY THE COPYRIGHT HOLDERS AND CONTRIBUTORS "AS IS"
// AND ANY EXPRESS OR IMPLIED WARRANTIES, INCLUDING, BUT NOT LIMITED TO, THE
// IMPLIED WARRANTIES OF MERCHANTABILITY AND FITNESS FOR A PARTICULAR PURPOSE
// ARE DISCLAIMED. IN NO EVENT SHALL THE COPYRIGHT HOLDER OR CONTRIBUTORS BE
// LIABLE FOR ANY DIRECT, INDIRECT, INCIDENTAL, SPECIAL, EXEMPLARY, OR
// CONSEQUENTIAL DAMAGES (INCLUDING, BUT NOT LIMITED TO, PROCUREMENT OF
// SUBSTITUTE GOODS OR SERVICES; LOSS OF USE, DATA, OR PROFITS; OR BUSINESS
// INTERRUPTION) HOWEVER CAUSED AND ON ANY THEORY OF LIABILITY, WHETHER IN
// CONTRACT, STRICT LIABILITY, OR TORT (INCLUDING NEGLIGENCE OR OTHERWISE)
// ARISING IN ANY WAY OUT OF THE USE OF THIS SOFTWARE, EVEN IF ADVISED OF THE
// POSSIBILITY OF SUCH DAMAGE.

#ifndef IMAGE_TRANSPORT__JPEG_SOURCE_HPP_
#define IMAGE_TRANSPORT__JPEG_SOURCE_HPP_

#include <functional>

#include "sensor_msgs/msg/compressed_image.hpp"
#include "sensor_msgs/msg/image.hpp"
#include "image_transport/visibility_control.hpp"

namespace image_transport
{

/// Synchronous suppliers for two representations of the same capture.
/// A null result means that representation is unavailable for this frame.
using JpegSource = std::function<sensor_msgs::msg::CompressedImage::ConstSharedPtr ()>;
using RawImageSource = std::function<sensor_msgs::msg::Image::ConstSharedPtr ()>;

/// Optional interface for plugins which can forward a complete JPEG frame.
/// Kept separate from PublisherPlugin so existing plugin binaries still load.
class IMAGE_TRANSPORT_PUBLIC JpegPublisherPlugin
{
public:
  virtual ~JpegPublisherPlugin();
  /// True when the current transport configuration accepts source JPEG bytes.
  virtual bool acceptsJpeg() const = 0;
  virtual void publishJpeg(const sensor_msgs::msg::CompressedImage & jpeg) const = 0;
};

}  // namespace image_transport

#endif  // IMAGE_TRANSPORT__JPEG_SOURCE_HPP_
