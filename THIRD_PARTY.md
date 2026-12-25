# 함께 쓰는 것들의 라이선스 (Third-party notices)

이 저장소의 소스코드는 [MIT 라이선스](LICENSE)입니다. 아래의 것들은 저마다의 라이선스를 그대로 따릅니다.
The source code in this repository is under the MIT License. The items below keep their own licenses.

| 무엇 | 어디에 | 라이선스 |
|---|---|---|
| [JUCE 8](https://github.com/juce-framework/JUCE) | 저장소에 없음. 빌드할 때 내려받음 (fetched at build time) | AGPLv3 또는 JUCE 상용 라이선스 |
| Steinberg VST3 SDK | 저장소에 없음. JUCE에 들어 있음 (bundled with JUCE) | GPLv3 또는 Steinberg VST3 라이선스 |
| [SADIE II Database](https://www.york.ac.uk/sadie-project/database.html), Copyright University of York | `data/sadie_hrir.xtch` (테스트와 도구에만 씀) | [Apache License 2.0](data/SADIE_II_LICENSE.txt) |
| 화면 글꼴 LucidField Sans (Adobe의 Source 글꼴을 줄여 만듦) | `assets/*.ttf` | [SIL Open Font License 1.1](assets/OFL.txt) |

## 빌드한 플러그인을 나눠 줄 때 (Distributing a build)

빌드한 플러그인에는 JUCE와 VST3 SDK가 들어갑니다. 둘을 오픈소스 조건으로 쓰면 빌드한 플러그인 전체가 AGPLv3 조건(소스 공개 등)을 따라야 합니다. JUCE의 상용 라이선스를 쓰면 그 조건을 따릅니다. 이 저장소의 소스만 가져다 쓸 때는 MIT 조건만 지키면 됩니다.
A built plugin contains JUCE and the VST3 SDK. Used under their open-source terms, the build as a whole has to follow the AGPLv3. The MIT License covers the source code of this repository.

VST is a trademark of Steinberg Media Technologies GmbH.
