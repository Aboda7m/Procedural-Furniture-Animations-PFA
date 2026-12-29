# Third-party parts

Nothing of others is included in this repository.

## Downloaded by the build and linked into the DLL

| Part | License |
|---|---|
| [CommonLibSSE-NG](https://github.com/alandtse/CommonLibVR) at `539d4ce50969e8d23f4d507a7bc3dd955a4de93f` | MIT, Copyright (c) 2018 Ryan-rsm-McKenzie |
| [CommonLibSSE-GG](https://github.com/eddoursul/CommonLibSSE-GG) at `5507da62fef3853b15e6285f9a758b17c58f95b7`, only for the Skyrim 1.7 DLL; `build_1.7.ps1` changes two lines of it | MIT, Copyright (c) 2018 Ryan-rsm-McKenzie |
| [spdlog](https://github.com/gabime/spdlog) 1.15.2 | MIT, Copyright (c) 2016 Gabi Melman |
| [DirectXMath](https://github.com/microsoft/DirectXMath), [DirectXTK](https://github.com/microsoft/DirectXTK) | MIT, Copyright (c) Microsoft Corporation |

The MIT license, for the parts above:

> Permission is hereby granted, free of charge, to any person obtaining a copy of this software and associated documentation files
> (the "Software"), to deal in the Software without restriction, including without limitation the rights to use, copy, modify, merge,
> publish, distribute, sublicense, and/or sell copies of the Software, and to permit persons to whom the Software is furnished to do
> so, subject to the following conditions:
>
> The above copyright notice and this permission notice shall be included in all copies or substantial portions of the Software.
>
> THE SOFTWARE IS PROVIDED "AS IS", WITHOUT WARRANTY OF ANY KIND, EXPRESS OR IMPLIED, INCLUDING BUT NOT LIMITED TO THE WARRANTIES OF
> MERCHANTABILITY, FITNESS FOR A PARTICULAR PURPOSE AND NONINFRINGEMENT. IN NO EVENT SHALL THE AUTHORS OR COPYRIGHT HOLDERS BE LIABLE
> FOR ANY CLAIM, DAMAGES OR OTHER LIABILITY, WHETHER IN AN ACTION OF CONTRACT, TORT OR OTHERWISE, ARISING FROM, OUT OF OR IN
> CONNECTION WITH THE SOFTWARE OR THE USE OR OTHER DEALINGS IN THE SOFTWARE.

## Used at run time, not included

SKSE64 and Address Library for SKSE Plugins. HDT-SMP and CBPC are neither needed nor touched: the plugin only runs after them.

## Used by a tool, not included

`tools/simulate/export_clip.py` can read `.hkx` files with [PyNifly](https://github.com/BadDogSkyrim/PyNifly) (GPL-3.0), which you
download yourself.
