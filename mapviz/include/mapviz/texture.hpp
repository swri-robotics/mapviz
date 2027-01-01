// *****************************************************************************
//
// Copyright (c) 2026, Southwest Research Institute® (SwRI®)
//
// Redistribution and use in source and binary forms, with or without
// modification, are permitted provided that the following conditions are met:
//     * Redistributions of source code must retain the above copyright
//       notice, this list of conditions and the following disclaimer.
//     * Redistributions in binary form must reproduce the above copyright
//       notice, this list of conditions and the following disclaimer in the
//       documentation and/or other materials provided with the distribution.
//     * Neither the name of the Southwest Research Institute® (SwRI®) nor the
//       names of its contributors may be used to endorse or promote products
//       derived from this software without specific prior written permission.
//
// THIS SOFTWARE IS PROVIDED BY THE COPYRIGHT HOLDERS AND CONTRIBUTORS "AS IS"
// AND ANY EXPRESS OR IMPLIED WARRANTIES, INCLUDING, BUT NOT LIMITED TO, THE
// IMPLIED WARRANTIES OF MERCHANTABILITY AND FITNESS FOR A PARTICULAR PURPOSE
// ARE DISCLAIMED. IN NO EVENT SHALL THE COPYRIGHT HOLDER OR CONTRIBUTORS BE LIABLE FOR ANY
// DIRECT, INDIRECT, INCIDENTAL, SPECIAL, EXEMPLARY, OR CONSEQUENTIAL DAMAGES
// (INCLUDING, BUT NOT LIMITED TO, PROCUREMENT OF SUBSTITUTE GOODS OR SERVICES;
// LOSS OF USE, DATA, OR PROFITS; OR BUSINESS INTERRUPTION) HOWEVER CAUSED AND
// ON ANY THEORY OF LIABILITY, WHETHER IN CONTRACT, STRICT LIABILITY, OR TORT
// (INCLUDING NEGLIGENCE OR OTHERWISE) ARISING IN ANY WAY OUT OF THE USE OF THIS
// SOFTWARE, EVEN IF ADVISED OF THE POSSIBILITY OF SUCH DAMAGE.
//
// *****************************************************************************

#ifndef MAPVIZ__TEXTURE_HPP_
#define MAPVIZ__TEXTURE_HPP_

#include <QImage>
#include <QOpenGLFunctions>

namespace mapviz
{
/**
 * An OpenGL texture that a display fills with an image, and only fills again
 * when it has to.
 *
 * It doesn't keep the image, so the display has to, for when NeedsUpload() says
 * that the texture has none.  That happens when the canvas gets another OpenGL
 * context: the display calls Release() in its ReleaseGl(), and the next Draw()
 * then uploads the image again.
 *
 * Upload(), Bind() and Release() need the canvas's OpenGL context.  Destroying
 * this doesn't free the texture, since that context isn't always current then.
 */
class Texture
{
public:
  enum class Scaling
  {
    Sharp,     ///< Shows the image's pixels as squares.
    Smooth,
    Mipmapped  ///< Smooth, also when it is drawn much smaller than the image.
  };

  /// What is drawn for texture coordinates outside of the image.
  enum class Edges
  {
    Clamp,  ///< The nearest pixel of the image.
    Repeat  ///< The image again.
  };

  explicit Texture(Scaling scaling, Edges edges = Edges::Clamp);
  ~Texture() = default;

  Texture(const Texture &) = delete;
  Texture & operator=(const Texture &) = delete;
  /// Leaves @p other without a texture.
  Texture(Texture && other) noexcept;
  /// Release() this first, if it has a texture.
  Texture & operator=(Texture && other) noexcept;

  /// Says that the image has changed.
  void Invalidate() {current_ = false;}

  /// Whether the image has to be uploaded before the texture is drawn.
  bool NeedsUpload() const {return id_ == 0 || !current_;}

  /// Whether there is a texture to Release().
  bool Exists() const {return id_ != 0;}

  /// Fills the texture with an image, with its first row at texture coordinate
  /// 0.  One that is larger than the GPU takes, often 16384 pixels each way, is
  /// scaled down.  Texture coordinates from 0 to 1 still cover all of it.
  /// @param format      GL_RGBA, GL_BGRA, GL_RGB, GL_BGR or GL_LUMINANCE, with a
  ///                    byte for each channel
  /// @param row_length  how far apart the rows start, in pixels, or 0 if there is
  ///                    nothing between them
  /// @return whether the image was scaled down
  bool Upload(GLenum format, int width, int height, const void * pixels, int row_length = 0);

  /// Has what is drawn next use this texture.
  void Bind() const;

  /// Frees the texture.  Upload() makes another.
  void Release();

protected:
  /// The image given to Upload(), with its width and height each scaled down to
  /// @p max_side if they are larger.
  static QImage ScaledDown(
    GLenum format, int width, int height, const void * pixels, int row_length, int max_side);

  GLuint id_ = 0;
  /// The texture has the latest image.
  bool current_ = false;

private:
  Scaling scaling_;
  Edges edges_;
};
}  // namespace mapviz

#endif  // MAPVIZ__TEXTURE_HPP_
