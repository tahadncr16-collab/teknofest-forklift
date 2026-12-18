---
name: git-workflow
description: Coordinator'ın git commit ve GitHub push kuralları. Sadece coordinator kullanır; diğer ajanlar commit atmaz.
---

# git-workflow

- Dal: `main` her zaman çalışır durumdadır. Faz işleri `feat/<faz>-<konu>` dalında yürür, doğrulama kapısı geçince `main`'e birleşir.
- Commit yalnızca **ros2-verify + visual-inspection PASS** sonrasında.
- Mesaj formatı (Conventional Commits): `<tür>(<kapsam>): <özet>` — tür: feat, fix, docs, test, refactor, chore; kapsam: paket adı veya `docs`, `agents`.
  Örnek: `feat(robot_description): diff-drive şasi + lidar/imu/rgbd sensörleri`
- Commit gövdesinde: doğrulama özeti (build OK, Hz değerleri, visual RESULT).
- Asla commit'lenmez: `build/ install/ log/ artifacts/`, şifre/token. Seçilmiş denetim görselleri `docs/media/` altına kopyalanarak commit'lenebilir.
- GitHub: uzak repo `origin`. Push öncesi `git status` temiz ve `git log -1` kontrol edilir. Kimlik doğrulama kullanıcıya aittir (`gh auth login`); ajan token istemez/oluşturmaz.
