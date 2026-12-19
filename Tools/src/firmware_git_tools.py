import subprocess, os, sys, glob, re, shutil

def osGitCommand():
	# Determine the shell git command based on the current platform
	# For windows, we assume that the git binary is in the default install location
	os_git_command = ""
	# Prefer a git on the PATH (works on every platform, including Python 3)
	if shutil.which("git"):
		return "git"
	if sys.platform.startswith('linux') or sys.platform.startswith('darwin'):
		os_git_command = "git"
	elif sys.platform.startswith('win32'):
		github_path = os.environ['LOCALAPPDATA'] + "\\GitHub\\"
		
		# First, check if git is installed in AppData\Local (this seems to happen with some git installs)
		if os.path.exists(os.environ['LOCALAPPDATA'] + "\\Programs\\Git\\"):
			os_git_command = "\"" + os.environ['LOCALAPPDATA'] + "\\Programs\\Git\\bin\\git.exe" + "\""
		
		# Check for git installed with GFW (https://windows.github.com/)
		elif os.path.exists(github_path):
			PortableGit = glob.glob(os.path.join(github_path, "PortableGit*"))
			if PortableGit:
				git_path = PortableGit[0]

				# Look for the git binary in the old and new locations
				git_binary_options = ["\\bin\\git.exe", "\\cmd\\git.exe"] 
				for binary in git_binary_options:
					git_binary = git_path + binary
					if os.path.isfile(git_binary):
						os_git_command = "\"" + git_binary + "\""
						break
		else:
			# If not, git is either in Program Files or Program Files (x86)
			if 'PROGRAMFILES(X86)' in os.environ:
				os_git_command = "\"" + os.environ['PROGRAMFILES(X86)'] + "\\Git\\bin\\git.exe" + "\""
			else:
				os_git_command = "\"" + os.environ['PROGRAMFILES'] + "\\Git\\bin\\git.exe" + "\""

	# Check that a git command was found
	if os_git_command == "":
		sys.exit("ERROR: Git command not found for this operating system")

	return os_git_command

def gitIdentity():
	os_git_command = osGitCommand()
	git_identity = ''
	try:
		# Get the current git info
		cmd = " ".join([os_git_command, "describe", "--tags", "--dirty", "--long"])
		p = subprocess.Popen(cmd, shell=True, stdout=subprocess.PIPE).stdout
		git_identity = p.read().strip().decode('utf-8', 'replace')
		p.close()
	except Exception:
		pass
	finally:
		return git_identity

def gitBranch():
	os_git_command = osGitCommand()
	cmd = " ".join([os_git_command, "branch", "--list"])
	p = subprocess.Popen(cmd, shell=True, stdout=subprocess.PIPE).stdout
	re_branch = re.search(r"\*\s(.*)\n", p.read().decode('utf-8', 'replace'))
	git_branch = re_branch.group(1)
	p.close()
	if re.search(r"(no branch)", git_branch):
		git_branch = "no branch"
	elif re.search(r"(detached) from [a-f0-9]{7}", git_branch):
		git_branch = "detached"
	return git_branch
