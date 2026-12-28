#pragma once

#include <string>

namespace hako::robots::physics::impl
{

class IRenderContext
{
public:
    IRenderContext() = default;
    IRenderContext(const IRenderContext&) = delete;
    IRenderContext& operator=(const IRenderContext&) = delete;
    virtual ~IRenderContext() = default;

    virtual bool open(std::string& error) = 0;
    // On failure the caller's thread state must already be restored.
    virtual bool make_current(std::string& error) = 0;
    virtual void restore() noexcept = 0;
};

class RenderContextGuard
{
public:
    RenderContextGuard(IRenderContext& context, std::string& error)
        : context_(context), current_(context.make_current(error))
    {
    }
    RenderContextGuard(const RenderContextGuard&) = delete;
    RenderContextGuard& operator=(const RenderContextGuard&) = delete;

    ~RenderContextGuard()
    {
        if (current_) {
            context_.restore();
        }
    }

    explicit operator bool() const { return current_; }

private:
    IRenderContext& context_;
    bool current_;
};

}  // namespace hako::robots::physics::impl
