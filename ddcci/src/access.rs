// SPDX-License-Identifier: GPL-2.0-only
//
// Who may open vc4d's /scheme/ddc: root, and the members of the group
// `display` (redox-rpi#917). Redox writes /etc/group as
// "name;x;gid;member,member" and /etc/passwd as "name;uid;gid;...". A
// caller counts as a member when its gid is the group's, or when its user
// name is in the member list (the caller context has no supplementary
// groups).

/// The group that may use DDC/CI besides root.
pub const GROUP: &str = "display";

/// The gid and member names of `group` in an /etc/group text.
fn group_entry<'a>(group_text: &'a str, group: &str) -> Option<(u32, Vec<&'a str>)> {
    group_text.lines().find_map(|line| {
        let mut fields = line.split(';');
        if fields.next()? != group {
            return None;
        }
        let _password = fields.next()?;
        let gid = fields.next()?.trim().parse().ok()?;
        let members = fields.next().unwrap_or("").split(',').map(str::trim).filter(|m| !m.is_empty()).collect();
        Some((gid, members))
    })
}

/// The uid of user `name` in an /etc/passwd text.
fn uid_of(passwd_text: &str, name: &str) -> Option<u32> {
    passwd_text.lines().find_map(|line| {
        let mut fields = line.split(';');
        if fields.next()? != name {
            return None;
        }
        fields.next()?.trim().parse().ok()
    })
}

/// Whether a caller with `uid` and `gid` may use DDC/CI.
pub fn allowed(uid: u32, gid: u32, group_text: &str, passwd_text: &str) -> bool {
    if uid == 0 {
        return true;
    }
    let Some((group_gid, members)) = group_entry(group_text, GROUP) else {
        return false;
    };
    gid == group_gid || members.iter().any(|m| uid_of(passwd_text, m) == Some(uid))
}

#[cfg(test)]
mod tests {
    use super::*;

    const PASSWD: &str = "root;0;0;root;/root;/usr/bin/ion\nuser;1000;1000;user;/home/user;/usr/bin/ion\nguest;1001;1001;;/home/guest;/usr/bin/ion\n";
    const GROUP_TEXT: &str = "root;x;0;root\nuser;x;1000;user\nsudo;x;1;user\ndisplay;x;1002;user\n";

    #[test]
    fn root_always() {
        assert!(allowed(0, 0, "", ""));
    }

    #[test]
    fn member_by_name() {
        assert!(allowed(1000, 1000, GROUP_TEXT, PASSWD));
        assert!(!allowed(1001, 1001, GROUP_TEXT, PASSWD));
    }

    #[test]
    fn member_by_gid() {
        assert!(allowed(1001, 1002, GROUP_TEXT, PASSWD));
    }

    #[test]
    fn no_group() {
        assert!(!allowed(1000, 1000, "user;x;1000;user\n", PASSWD));
        assert!(!allowed(1000, 1000, "display;x;notanumber;user\n", PASSWD));
    }

    #[test]
    fn empty_members() {
        assert!(!allowed(1000, 1000, "display;x;1002;\n", PASSWD));
        assert!(!allowed(1000, 1000, "display;x;1002\n", PASSWD));
    }
}
